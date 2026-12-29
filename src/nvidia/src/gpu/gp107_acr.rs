// SPDX-License-Identifier: MIT
//! Decode the GP107 HS ACR firmware format and prepare a local load image.
//! Format references: Linux v6.8 Nouveau include/nvfw/{acr,fw,hs}.h,
//! nvkm/falcon/fw.c and nvkm/subdev/acr/gp102.c. This module writes host buffers.

use core::ops::Range;

/// Why a GP107 ACR firmware image or output buffer was rejected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// A container, section layout, signature slot, or bootloader is malformed.
    Firmware,
    /// The shadow and protected region arguments are unaligned, non-adjacent,
    /// or too large to encode.
    Region,
    /// A boot-descriptor address is misaligned or its address span overflows.
    Placement,
    /// The output buffer is shorter than the image or not the required length.
    Output,
}

/// A parsed GP107 high-secure ACR image and its SEC2 bootloader.
///
/// Section ranges are byte offsets and byte lengths within the image, not GPU
/// addresses. `bootloader` and `boot_address` describe the code that receives
/// the boot descriptor.
pub struct AcrFirmware<'a> {
    /// Bootloader instruction bytes extracted from the SEC2 bootloader container.
    pub bootloader: &'a [u8],
    /// Falcon instruction-memory byte address where `bootloader` is loaded.
    /// The bootloader container stores this value in 256-byte units.
    pub boot_address: u32,
    non_secure_code: Range<u32>,
    secure_code: Range<u32>,
    dmem: Range<u32>,
    image: &'a [u8],
    signature_offset: usize,
    production: &'a [u8],
    debug: &'a [u8],
    stock_load: bool,
}

/// Raw GP107 OBJACR+0x1f0 assets from NVIDIA driver 580.178.04 bundle 0x1143150.
/// The separate SEC2 bootloader is identical in NVIDIA's tagged bundle and
/// the installed GP107 Linux firmware container.
pub struct StockLoad<'a> {
    /// Firmware image bytes.
    pub image: &'a [u8],
    /// 36-byte load layout: non-secure code offset and size at 0 and 4, DMEM
    /// offset and size at 8 and 12, app count at 16, and secure code offset and
    /// size at 20 and 24.
    pub layout: &'a [u8],
    /// 16-byte production signature.
    pub production: &'a [u8],
    /// 16-byte debug signature.
    pub debug: &'a [u8],
    /// Little-endian u32 offset of the signature slot within `image`.
    pub patch_location: &'a [u8],
    /// Little-endian u32 signature patch index; must be zero.
    pub patch_index: &'a [u8],
}

struct Container<'a> {
    header: &'a [u8],
    image: &'a [u8],
}

fn u32_at(data: &[u8], offset: usize) -> Result<u32, Error> {
    let bytes = slice(data, offset, 4)?;
    Ok(u32::from_le_bytes(
        bytes.try_into().map_err(|_| Error::Firmware)?,
    ))
}

fn slice(data: &[u8], at: usize, size: usize) -> Result<&[u8], Error> {
    data.get(at..at.checked_add(size).ok_or(Error::Firmware)?)
        .ok_or(Error::Firmware)
}

fn overlap<T: Ord + Copy>(a: &Range<T>, b: &Range<T>) -> bool {
    a.start < b.end && b.start < a.end
}

fn container(data: &[u8], header_len: usize) -> Result<Container<'_>, Error> {
    if u32_at(data, 0)? != 0x10de
        || u32_at(data, 4)? != 1
        || u32_at(data, 8)? as usize != data.len()
    {
        return Err(Error::Firmware);
    }
    let header_at = u32_at(data, 12)? as usize;
    let image_at = u32_at(data, 16)? as usize;
    let image_len = u32_at(data, 20)? as usize;
    let header = slice(data, header_at, header_len)?;
    let image = slice(data, image_at, image_len)?;
    // Both ends are inside `data`, so neither sum wraps.
    if overlap(
        &(header_at..header_at + header_len),
        &(image_at..image_at + image_len),
    ) {
        return Err(Error::Firmware);
    }
    Ok(Container { header, image })
}

fn segment(start: u32, len: u32, image_len: usize) -> Result<Range<u32>, Error> {
    let end = start.checked_add(len).ok_or(Error::Firmware)?;
    if len == 0 || end as usize > image_len {
        return Err(Error::Firmware);
    }
    Ok(start..end)
}

fn parse_bootloader(data: &[u8]) -> Result<(&[u8], u32), Error> {
    let boot = container(data, 24)?;
    let address = u32_at(boot.header, 0)?
        .checked_mul(256)
        .ok_or(Error::Firmware)?;
    let code_size = u32_at(boot.header, 12)? as usize;
    if code_size == 0 {
        return Err(Error::Firmware);
    }
    let code = slice(boot.image, u32_at(boot.header, 8)? as usize, code_size)?;
    Ok((code, address))
}

/// Validates that the declared code and DMEM sections do not overlap and that
/// the rounded secure-code span used by the boot descriptor fits the image.
fn validate_sections(
    non_secure_code: &Range<u32>,
    secure_code: &Range<u32>,
    dmem: &Range<u32>,
    signature_offset: usize,
    image_len: usize,
) -> Result<(), Error> {
    let secure_start = secure_code
        .start
        .checked_next_multiple_of(0x100)
        .ok_or(Error::Firmware)?;
    let secure_size = secure_code.end - secure_code.start;
    let secure_end = secure_start
        .checked_add(secure_size)
        .ok_or(Error::Firmware)?;
    if secure_end as usize > image_len {
        return Err(Error::Firmware);
    }
    let secure_span = secure_start..secure_end;
    if overlap(non_secure_code, dmem)
        || overlap(non_secure_code, &secure_span)
        || overlap(dmem, &secure_span)
        || signature_offset < dmem.start as usize
        || signature_offset.checked_add(16).ok_or(Error::Firmware)? > dmem.end as usize
    {
        return Err(Error::Firmware);
    }
    Ok(())
}

impl<'a> AcrFirmware<'a> {
    /// Parses a GP107 high-secure ACR ucode container and its SEC2 bootloader
    /// container.
    ///
    /// Each container header and image must not overlap. The load layout must
    /// declare exactly one application, both signatures must be 16 bytes, the
    /// signature patch index must be zero, and the signature slot must lie
    /// inside DMEM. The non-secure, secure, and DMEM spans must not overlap, and
    /// the secure span rounded up to a 256-byte start must fit in the image.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Firmware`] if either container, the load layout, the
    /// signatures, or the patch index is malformed, or if any section or
    /// signature span is out of bounds or overlaps another.
    pub fn parse(ucode: &'a [u8], bootloader: &'a [u8]) -> Result<Self, Error> {
        let (bootloader, boot_address) = parse_bootloader(bootloader)?;
        let code = container(ucode, 32)?;
        let load = slice(
            ucode,
            u32_at(code.header, 24)? as usize,
            u32_at(code.header, 28)? as usize,
        )?;
        let apps = u32_at(load, 16)? as usize;
        if apps != 1
            || u32_at(code.header, 4)? != 16
            || u32_at(code.header, 12)? != 16
            || u32_at(ucode, u32_at(code.header, 20)? as usize)? != 0
        {
            return Err(Error::Firmware);
        }
        let non_secure_code = segment(u32_at(load, 0)?, u32_at(load, 4)?, code.image.len())?;
        let secure_code = segment(u32_at(load, 20)?, u32_at(load, 24)?, code.image.len())?;
        let dmem = segment(u32_at(load, 8)?, u32_at(load, 12)?, code.image.len())?;
        let signature = |offset| slice(ucode, u32_at(code.header, offset)? as usize, 16);
        let signature_offset = u32_at(ucode, u32_at(code.header, 16)? as usize)? as usize;
        validate_sections(
            &non_secure_code,
            &secure_code,
            &dmem,
            signature_offset,
            code.image.len(),
        )?;
        Ok(Self {
            bootloader,
            boot_address,
            non_secure_code,
            secure_code,
            dmem,
            image: code.image,
            signature_offset,
            production: signature(8)?,
            debug: signature(0)?,
            stock_load: false,
        })
    }

    /// Decode NVIDIA's raw tagged high-security image with the shared GP107 Linux
    /// SEC2 bootloader container. Region and signature preparation then use
    /// the same code as the legacy Linux image; stock loads differ in the
    /// 0x54-byte boot descriptor length and the `0xc` word at descriptor
    /// offset 0x22c.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Firmware`] if the layout, signatures, or patch words
    /// have the wrong length, the app count is not one, the patch index is
    /// nonzero, the bootloader is malformed, or any section or signature span
    /// is out of bounds or overlaps another.
    #[inline(never)]
    pub fn parse_stock_load(load: &StockLoad<'a>, bootloader: &'a [u8]) -> Result<Self, Error> {
        if load.layout.len() != 36
            || load.production.len() != 16
            || load.debug.len() != 16
            || load.patch_location.len() != 4
            || load.patch_index.len() != 4
            || u32_at(load.layout, 16)? != 1
            || u32_at(load.patch_index, 0)? != 0
        {
            return Err(Error::Firmware);
        }
        let part = |offset, length| {
            segment(
                u32_at(load.layout, offset)?,
                u32_at(load.layout, length)?,
                load.image.len(),
            )
        };
        let non_secure_code = part(0, 4)?;
        let secure_code = part(20, 24)?;
        let dmem = part(8, 12)?;
        let signature_offset = u32_at(load.patch_location, 0)? as usize;
        validate_sections(
            &non_secure_code,
            &secure_code,
            &dmem,
            signature_offset,
            load.image.len(),
        )?;
        let (bootloader, boot_address) = parse_bootloader(bootloader)?;
        Ok(Self {
            bootloader,
            boot_address,
            non_secure_code,
            secure_code,
            dmem,
            image: load.image,
            signature_offset,
            production: load.production,
            debug: load.debug,
            stock_load: true,
        })
    }

    /// Byte range of non-secure code within the firmware image.
    pub fn non_secure_code(&self) -> Range<u32> {
        self.non_secure_code.clone()
    }

    /// Byte range of secure code within the firmware image. The boot descriptor
    /// rounds the start up to a 256-byte boundary but keeps this byte length.
    pub fn secure_code(&self) -> Range<u32> {
        self.secure_code.clone()
    }

    /// Byte range of DMEM data within the firmware image.
    pub fn dmem(&self) -> Range<u32> {
        self.dmem.clone()
    }

    /// Size in bytes of the firmware image.
    pub fn image_size(&self) -> usize {
        self.image.len()
    }

    /// Prepares the ACR *load* image with the actual GPU addresses.
    ///
    /// `shadow` and `protected` are GPU virtual byte addresses and `size` is a
    /// byte length. All three must be 256 KiB (0x40000) aligned, `size` must be
    /// nonzero, and `protected` must equal `shadow + size` so the shadow and
    /// protected regions are adjacent. The protected end address must also fit
    /// in a 32-bit count of 256-byte units.
    ///
    /// `output` may be larger than [`Self::image_size`]; only the first
    /// `image_size()` bytes are used, and bytes beyond them are left untouched.
    /// The call copies the whole image into `output[..image_size()]`, replaces
    /// the signature at `signature_offset` with the selected production or
    /// debug signature, and writes the descriptor words at `dmem.start + 0x210`,
    /// `+0x21c`, `+0x220`, `+0x224`, `+0x228`, `+0x22c`, `+0x230`, `+0x234`, and
    /// `+0x238` (the word at `+0x22c` is `0xc` for a stock load and `0xf`
    /// otherwise; other bytes in the descriptor span keep the image contents).
    /// The region descriptor belongs to writable firmware data. No payload is
    /// executed until a hardware backend binds and starts the bootloader.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Region`] for a zero size, an unaligned or non-adjacent
    /// shadow/protected placement, or an unencodable end address.
    /// Returns [`Error::Firmware`] if the descriptor does not fit inside DMEM or
    /// its fields overlap the signature slot.
    /// Returns [`Error::Output`] if `output` is shorter than `image_size()`.
    pub fn prepare_load(
        &self,
        shadow: u64,
        protected: u64,
        size: u32,
        debug_device: bool,
        output: &mut [u8],
    ) -> Result<(), Error> {
        const ALIGNMENT: u64 = 0x40000;
        let end = protected
            .checked_add(u64::from(size))
            .ok_or(Error::Region)?;
        if size == 0
            || (shadow | protected | u64::from(size)) & (ALIGNMENT - 1) != 0
            || shadow.checked_add(u64::from(size)) != Some(protected)
            || end >> 8 > u64::from(u32::MAX)
        {
            return Err(Error::Region);
        }
        let offset = self.dmem.start as usize;
        let descriptor_end = offset.checked_add(0x23c).ok_or(Error::Firmware)?;
        if descriptor_end > self.dmem.end as usize {
            return Err(Error::Firmware);
        }
        let fields = [
            (0x210, 1),
            (0x21c, 2),
            (0x220, (protected >> 8) as u32),
            (0x224, (end >> 8) as u32),
            (0x228, 1),
            (0x22c, if self.stock_load { 0xc } else { 0xf }),
            (0x230, 0xc),
            (0x234, 2),
            (0x238, (shadow >> 8) as u32),
        ];
        let signature_end = self.signature_offset + self.production.len();
        if fields.iter().any(|&(field, _)| {
            let start = offset + field;
            self.signature_offset < start + 4 && start < signature_end
        }) {
            return Err(Error::Firmware);
        }
        let output = self.copy_signed_image(debug_device, output)?;
        let descriptor = &mut output[offset..descriptor_end];
        for (offset, value) in fields {
            crate::le::idx::copy(&mut descriptor[offset..offset + 4], &value.to_le_bytes());
        }
        Ok(())
    }
    /// Copies an unmodified ACR unload payload and installs its selected signature.
    ///
    /// `output` may be larger than [`Self::image_size`]. The call overwrites
    /// exactly `output[..image_size()]` with the image and replaces the
    /// signature at `signature_offset` with the production or debug signature
    /// selected by `debug_device`; bytes beyond `image_size()` are untouched.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Output`] if `output` is shorter than `image_size()`.
    pub fn prepare_unload(&self, debug_device: bool, output: &mut [u8]) -> Result<(), Error> {
        self.copy_signed_image(debug_device, output).map(|_| ())
    }

    fn copy_signed_image<'b>(
        &self,
        debug_device: bool,
        output: &'b mut [u8],
    ) -> Result<&'b mut [u8], Error> {
        let output = output.get_mut(..self.image.len()).ok_or(Error::Output)?;
        for (byte, source) in output.iter_mut().zip(self.image.iter()) {
            *byte = core::hint::black_box(*source);
        }
        let signature = if debug_device {
            self.debug
        } else {
            self.production
        };
        for (byte, source) in output[self.signature_offset..self.signature_offset + signature.len()]
            .iter_mut()
            .zip(signature.iter())
        {
            *byte = core::hint::black_box(*source);
        }
        Ok(output)
    }

    /// Length in bytes of the packed v1 Falcon boot descriptor: `0x54` for a
    /// stock load and `0x4c` for a legacy Linux load.
    pub const fn boot_descriptor_bytes(&self) -> usize {
        if self.stock_load {
            0x54
        } else {
            0x4c
        }
    }

    /// Packs the v1 Falcon bootloader DMEM record, interpreted by the signed
    /// bootloader.
    ///
    /// `image_address` is a GPU virtual byte address that must be 256-byte
    /// aligned, with `image_address + image_size()` not overflowing `u64`. The
    /// two DMA addresses use the bound GPU virtual address space. The descriptor
    /// records the non-secure code start and byte length, the secure-code start
    /// rounded up to a 256-byte boundary with its original byte length, and the
    /// DMEM byte length. The rounded secure span must fit within the image.
    ///
    /// `output` must be exactly [`Self::boot_descriptor_bytes`] bytes long;
    /// larger buffers are rejected with [`Error::Output`]. Every byte of
    /// `output` is overwritten: it is zero-filled and then the little-endian
    /// words at offsets 32, 36, 40, 44, 48, 52, 56, 64, 68, and 72 are written;
    /// all other bytes, including 76..84 of a stock `0x54` descriptor, stay zero.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Output`] unless `output` has exactly
    /// `boot_descriptor_bytes()` bytes.
    /// Returns [`Error::Placement`] if `image_address` is not 256-byte aligned,
    /// the image span overflows `u64`, or the data address overflows.
    /// Returns [`Error::Firmware`] if the rounded secure-code span does not fit
    /// within the image.
    pub fn boot_descriptor(&self, image_address: u64, output: &mut [u8]) -> Result<(), Error> {
        if output.len() != self.boot_descriptor_bytes() {
            return Err(Error::Output);
        }
        if image_address & 0xff != 0
            || image_address
                .checked_add(self.image_size() as u64)
                .is_none()
        {
            return Err(Error::Placement);
        }
        let data_address = image_address
            .checked_add(u64::from(self.dmem.start))
            .ok_or(Error::Placement)?;
        let secure_offset = self
            .secure_code
            .start
            .checked_next_multiple_of(0x100)
            .ok_or(Error::Firmware)?;
        let secure_size = self.secure_code.end - self.secure_code.start;
        // The boot descriptor uses the rounded offset with the original byte
        // count. The ROM range check alone does not cover that encoded span.
        if secure_offset
            .checked_add(secure_size)
            .is_none_or(|end| end as usize > self.image_size())
        {
            return Err(Error::Firmware);
        }
        for word in output.as_chunks_mut::<4>().0 {
            crate::le::idx::copy(word, &core::hint::black_box(0u32).to_le_bytes());
        }
        for (offset, value) in [
            (32, 1),
            (36, image_address as u32),
            (40, (image_address >> 32) as u32),
            (44, self.non_secure_code.start),
            (48, self.non_secure_code.end - self.non_secure_code.start),
            (52, secure_offset),
            (56, secure_size),
            (64, data_address as u32),
            (68, (data_address >> 32) as u32),
            (72, self.dmem.end - self.dmem.start),
        ] {
            crate::le::idx::copy(&mut output[offset..offset + 4], &value.to_le_bytes());
        }
        Ok(())
    }
}

/// The two graphics processors GP107 asks SEC2 to bootstrap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GraphicsFalcon {
    Fecs,
    Gpccs,
}

impl GraphicsFalcon {
    fn id(self) -> u32 {
        match self {
            Self::Fecs => 2,
            Self::Gpccs => 3,
        }
    }
}

/// Why a bootstrap reply from SEC2 was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootstrapReplyError {
    /// The reply length, header, sequence, or Falcon ID did not match, or a
    /// required zero byte was nonzero.
    UnexpectedReply,
    /// SEC2 reported a nonzero firmware status.
    Firmware(u32),
}

/// The GP107 SEC2 queue owns the lifetime of this sequence ID. The command
/// requests a reset and an interrupt on completion. Wire format reference:
/// Nouveau Linux v6.8 include/nvfw/sec2.h and nvkm/falcon/cmdq.c.
///
/// Kept next to the GP107 SEC2 transport rather than sharing `gp104_sec2.rs`:
/// the two chips have different ring-boundary/minimum-size policies (see
/// `gp107_sec2.rs`), and this module's error/sequence types are GP107-specific.
pub fn bootstrap_command(falcon: GraphicsFalcon, sequence: u8) -> [u8; 16] {
    let mut command = [0; 16];
    crate::le::idx::copy(&mut command[..4], &[8, 16, 3, sequence]);
    crate::le::idx::copy(&mut command[12..], &falcon.id().to_le_bytes());
    command
}

/// A reply is accepted only for the outstanding sequence and requested Falcon.
///
/// # Errors
///
/// Returns [`BootstrapReplyError::UnexpectedReply`] if the reply is not 16
/// bytes or has the wrong header, sequence, or Falcon ID, or a required zero
/// byte is nonzero, and [`BootstrapReplyError::Firmware`] if SEC2 reports a
/// nonzero status.
pub fn check_bootstrap_reply(
    reply: &[u8],
    falcon: GraphicsFalcon,
    sequence: u8,
) -> Result<(), BootstrapReplyError> {
    let bad = BootstrapReplyError::UnexpectedReply;
    if reply.len() != 16
        || reply[0] != 8
        || reply[1] != 16
        || reply[3] != sequence
        || reply[4] != 0
        || u32_at(reply, 12).map_err(|_| bad)? != falcon.id()
    {
        return Err(bad);
    }
    match u32_at(reply, 8).map_err(|_| bad)? {
        0 => Ok(()),
        status => Err(BootstrapReplyError::Firmware(status)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gp107_sec2_checks_falcon_sequence_and_status() {
        for (falcon, id) in [(GraphicsFalcon::Fecs, 2), (GraphicsFalcon::Gpccs, 3)] {
            assert_eq!(
                bootstrap_command(falcon, 11),
                [8, 16, 3, 11, 0, 0, 0, 0, 0, 0, 0, 0, id, 0, 0, 0]
            );
            let mut reply = [8, 16, 0, 11, 0, 0, 0, 0, 0, 0, 0, 0, id, 0, 0, 0];
            assert_eq!(check_bootstrap_reply(&reply, falcon, 11), Ok(()));
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 12),
                Err(BootstrapReplyError::UnexpectedReply)
            );
            reply[8] = 5;
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 11),
                Err(BootstrapReplyError::Firmware(5))
            );
            reply[12] ^= 1;
            assert_eq!(
                check_bootstrap_reply(&reply, falcon, 11),
                Err(BootstrapReplyError::UnexpectedReply)
            );
        }
    }
}

#[cfg(test)]
mod parser_tests {
    extern crate std;
    use super::*;
    use std::vec;
    use std::vec::Vec;

    fn set_u32(data: &mut [u8], offset: usize, value: u32) {
        data[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }

    fn word(data: &[u8], offset: usize) -> u32 {
        u32::from_le_bytes(data[offset..offset + 4].try_into().unwrap())
    }

    fn bootloader(code_size: u32) -> Vec<u8> {
        let mut data = vec![0u8; 0x140];
        set_u32(&mut data, 0, 0x10de);
        set_u32(&mut data, 4, 1);
        set_u32(&mut data, 8, 0x140);
        set_u32(&mut data, 12, 0x20);
        set_u32(&mut data, 16, 0x40);
        set_u32(&mut data, 20, 0x100);
        set_u32(&mut data, 0x20, 0x10);
        set_u32(&mut data, 0x28, 0);
        set_u32(&mut data, 0x2c, code_size);
        data[0x40..0x140].fill(0xcc);
        data
    }

    fn ucode(
        non_secure: (u32, u32),
        secure: (u32, u32),
        dmem: (u32, u32),
        signature_offset: u32,
    ) -> Vec<u8> {
        let mut data = vec![0u8; 0x800];
        set_u32(&mut data, 0, 0x10de);
        set_u32(&mut data, 4, 1);
        set_u32(&mut data, 8, 0x800);
        set_u32(&mut data, 12, 0x20);
        set_u32(&mut data, 16, 0x200);
        set_u32(&mut data, 20, 0x600);
        set_u32(&mut data, 0x20, 0x740);
        set_u32(&mut data, 0x24, 16);
        set_u32(&mut data, 0x28, 0x760);
        set_u32(&mut data, 0x2c, 16);
        set_u32(&mut data, 0x30, 0x40);
        set_u32(&mut data, 0x34, 0x44);
        set_u32(&mut data, 0x38, 0x50);
        set_u32(&mut data, 0x3c, 28);
        set_u32(&mut data, 0x40, signature_offset);
        set_u32(&mut data, 0x44, 0);
        set_u32(&mut data, 0x50, non_secure.0);
        set_u32(&mut data, 0x54, non_secure.1);
        set_u32(&mut data, 0x58, dmem.0);
        set_u32(&mut data, 0x5c, dmem.1);
        set_u32(&mut data, 0x60, 1);
        set_u32(&mut data, 0x64, secure.0);
        set_u32(&mut data, 0x68, secure.1);
        data[0x200..0x800].fill(0xa5);
        data[0x740..0x750].fill(0x11);
        data[0x760..0x770].fill(0x22);
        data
    }

    fn layout(non_secure: (u32, u32), secure: (u32, u32), dmem: (u32, u32)) -> Vec<u8> {
        let mut layout = vec![0u8; 36];
        set_u32(&mut layout, 0, non_secure.0);
        set_u32(&mut layout, 4, non_secure.1);
        set_u32(&mut layout, 8, dmem.0);
        set_u32(&mut layout, 12, dmem.1);
        set_u32(&mut layout, 16, 1);
        set_u32(&mut layout, 20, secure.0);
        set_u32(&mut layout, 24, secure.1);
        layout
    }

    fn parse_ucode(
        boot: &[u8],
        non_secure: (u32, u32),
        secure: (u32, u32),
        dmem: (u32, u32),
        signature_offset: u32,
    ) -> Result<(), Error> {
        let data = ucode(non_secure, secure, dmem, signature_offset);
        AcrFirmware::parse(&data, boot).map(|_| ())
    }

    fn parse_stock(
        boot: &[u8],
        non_secure: (u32, u32),
        secure: (u32, u32),
        dmem: (u32, u32),
        signature_offset: u32,
    ) -> Result<(), Error> {
        let image = vec![0xa5; 0x600];
        let layout = layout(non_secure, secure, dmem);
        let production = [0x11; 16];
        let debug = [0x22; 16];
        let patch_location = signature_offset.to_le_bytes();
        let patch_index = 0u32.to_le_bytes();
        let load = StockLoad {
            image: &image,
            layout: &layout,
            production: &production,
            debug: &debug,
            patch_location: &patch_location,
            patch_index: &patch_index,
        };
        AcrFirmware::parse_stock_load(&load, boot).map(|_| ())
    }

    #[test]
    fn gp107_acr_accepts_valid_fixtures() {
        let boot = bootloader(0x80);
        let data = ucode((0, 0x100), (0x100, 0x80), (0x200, 0x400), 0x300);
        let firmware = AcrFirmware::parse(&data, &boot).unwrap();
        assert_eq!(firmware.bootloader.len(), 0x80);
        assert_eq!(firmware.boot_address, 0x1000);
        assert_eq!(firmware.non_secure_code(), 0..0x100);
        assert_eq!(firmware.secure_code(), 0x100..0x180);
        assert_eq!(firmware.dmem(), 0x200..0x600);
        assert_eq!(
            parse_stock(&boot, (0, 0x100), (0x100, 0x80), (0x200, 0x400), 0x300),
            Ok(())
        );
    }

    #[test]
    fn gp107_acr_rejects_overlapping_container_header_and_image() {
        let boot = bootloader(0x80);
        let mut data = ucode((0, 0x100), (0x100, 0x80), (0x200, 0x400), 0x300);
        set_u32(&mut data, 16, 0x10);
        assert_eq!(
            AcrFirmware::parse(&data, &boot).map(|_| ()),
            Err(Error::Firmware)
        );

        let valid = ucode((0, 0x100), (0x100, 0x80), (0x200, 0x400), 0x300);
        let mut boot_overlap = bootloader(0x80);
        set_u32(&mut boot_overlap, 16, 0x30);
        assert_eq!(
            AcrFirmware::parse(&valid, &boot_overlap).map(|_| ()),
            Err(Error::Firmware)
        );
    }

    #[test]
    fn gp107_acr_rejects_empty_bootloader_code_section() {
        let boot = bootloader(0);
        assert_eq!(
            parse_ucode(&boot, (0, 0x100), (0x100, 0x80), (0x200, 0x400), 0x300),
            Err(Error::Firmware)
        );
        assert_eq!(
            parse_stock(&boot, (0, 0x100), (0x100, 0x80), (0x200, 0x400), 0x300),
            Err(Error::Firmware)
        );
    }

    #[test]
    fn gp107_acr_rejects_nonzero_signature_patch_index() {
        let boot = bootloader(0x80);
        for index in [1, 16] {
            let mut data = ucode((0, 0x100), (0x100, 0x80), (0x200, 0x400), 0x300);
            set_u32(&mut data, 0x44, index);
            assert_eq!(
                AcrFirmware::parse(&data, &boot).map(|_| ()),
                Err(Error::Firmware)
            );
        }
    }

    #[test]
    fn gp107_acr_rejects_overlapping_code_and_dmem_sections() {
        let boot = bootloader(0x80);
        for (non_secure, secure, dmem) in [
            ((0, 0x500), (0x100, 0x80), (0x200, 0x400)),
            ((0, 0x100), (0x1f0, 0x10), (0x200, 0x400)),
        ] {
            assert_eq!(
                parse_ucode(&boot, non_secure, secure, dmem, 0x300),
                Err(Error::Firmware)
            );
            assert_eq!(
                parse_stock(&boot, non_secure, secure, dmem, 0x300),
                Err(Error::Firmware)
            );
        }
    }

    #[test]
    fn gp107_acr_boot_descriptor_rejects_wrapping_image_span() {
        let image = [0xa5u8; 0x600];
        let signature = [0x5a; 16];
        let firmware = AcrFirmware {
            bootloader: &[],
            boot_address: 0,
            non_secure_code: 0..0x100,
            secure_code: 0x100..0x180,
            dmem: 0x200..0x600,
            image: &image,
            signature_offset: 0x300,
            production: &signature,
            debug: &signature,
            stock_load: false,
        };
        let mut output = [0u8; 0x4c];
        assert_eq!(
            firmware.boot_descriptor(0xffff_ffff_ffff_fc00, &mut output),
            Err(Error::Placement)
        );
        assert_eq!(firmware.boot_descriptor(0x1000, &mut output), Ok(()));
        assert_eq!(
            u32::from_le_bytes(output[36..40].try_into().unwrap()),
            0x1000
        );
        assert_eq!(
            u32::from_le_bytes(output[64..68].try_into().unwrap()),
            0x1200
        );
    }

    #[test]
    fn gp107_acr_stock_boot_descriptor_writes_0x54_bytes() {
        let image = [0xa5u8; 0x600];
        let signature = [0x5a; 16];
        let firmware = AcrFirmware {
            bootloader: &[],
            boot_address: 0,
            non_secure_code: 0..0x100,
            secure_code: 0x100..0x180,
            dmem: 0x200..0x600,
            image: &image,
            signature_offset: 0x300,
            production: &signature,
            debug: &signature,
            stock_load: true,
        };
        assert_eq!(firmware.boot_descriptor_bytes(), 0x54);
        let mut output = [0xffu8; 0x54];
        assert_eq!(firmware.boot_descriptor(0x1000, &mut output), Ok(()));
        assert_eq!(word(&output, 32), 1);
        assert_eq!(word(&output, 36), 0x1000);
        assert_eq!(word(&output, 40), 0);
        assert_eq!(word(&output, 44), 0);
        assert_eq!(word(&output, 48), 0x100);
        assert_eq!(word(&output, 52), 0x100);
        assert_eq!(word(&output, 56), 0x80);
        assert_eq!(word(&output, 60), 0);
        assert_eq!(word(&output, 64), 0x1200);
        assert_eq!(word(&output, 68), 0);
        assert_eq!(word(&output, 72), 0x400);
        assert_eq!(&output[76..84], &[0; 8]);
        assert!(output[..32].iter().all(|&byte| byte == 0));
        for length in [0x4c, 0x55] {
            let mut wrong = vec![0xffu8; length];
            assert_eq!(
                firmware.boot_descriptor(0x1000, &mut wrong),
                Err(Error::Output)
            );
            assert!(wrong.iter().all(|&byte| byte == 0xff));
        }
    }
}

#[cfg(test)]
mod load_signature_tests {
    use super::*;

    #[test]
    fn load_rejects_a_signature_slot_that_overlaps_descriptor_fields() {
        let image = [0; 0x400];
        let signature = [0x5a; 16];
        let mut output = [0xff; 0x400];
        let mut firmware = AcrFirmware {
            bootloader: &[],
            boot_address: 0,
            non_secure_code: 0..4,
            secure_code: 4..8,
            dmem: 0x100..0x400,
            image: &image,
            signature_offset: 0x310,
            production: &signature,
            debug: &signature,
            stock_load: false,
        };
        for stock_load in [false, true] {
            firmware.stock_load = stock_load;
            firmware.signature_offset = 0x310;
            assert_eq!(
                firmware.prepare_load(0x40000, 0x80000, 0x40000, false, &mut output),
                Err(Error::Firmware)
            );
            firmware.signature_offset = 0x180;
            assert_eq!(
                firmware.prepare_load(0x40000, 0x80000, 0x40000, false, &mut output),
                Ok(())
            );
            assert_eq!(output[0x180..0x190], signature);
        }
    }

    #[test]
    fn prepare_load_writes_region_descriptor_fields() {
        let image = [0xa5u8; 0x400];
        let production = [0x5a; 16];
        let debug = [0x11; 16];
        for (stock_load, read_mask) in [(false, 0xf), (true, 0xc)] {
            let firmware = AcrFirmware {
                bootloader: &[],
                boot_address: 0,
                non_secure_code: 0x240..0x340,
                secure_code: 0x340..0x380,
                dmem: 0..0x240,
                image: &image,
                signature_offset: 0x100,
                production: &production,
                debug: &debug,
                stock_load,
            };
            let mut output = [0xffu8; 0x420];
            firmware
                .prepare_load(0x40000, 0x80000, 0x40000, false, &mut output)
                .unwrap();
            assert_eq!(&output[0x100..0x110], &production);
            for (offset, value) in [
                (0x210, 1),
                (0x21c, 2),
                (0x220, 0x800),
                (0x224, 0xc00),
                (0x228, 1),
                (0x22c, read_mask),
                (0x230, 0xc),
                (0x234, 2),
                (0x238, 0x400),
            ] {
                assert_eq!(
                    u32::from_le_bytes(output[offset..offset + 4].try_into().unwrap()),
                    value,
                    "offset {offset:#x}"
                );
            }
            assert_eq!(output[0x23c..0x240], [0xa5; 4]);
            assert_eq!(output[0x400..], [0xff; 0x20]);
        }
    }
}

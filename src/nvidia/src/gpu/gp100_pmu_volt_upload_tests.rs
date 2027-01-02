extern crate std;

use super::*;
use std::vec;
use std::vec::Vec;

use super::super::gp100_clock_move::{
    read_boot_snapshot, readiness_parts, readiness_parts_uploaded, NotReady as MoveNotReady,
    TableSetup,
};
use super::super::gp100_pmu_clk_groups::{
    self, tests::clk_image, AdcCalibration, CLK_ADC_VIN_COUNT, CLK_ADC_VIN_REGION_BYTES,
    CLK_DOMAIN_REGION_BYTES, CLK_FREQ_CONTROL_REGION_BYTES, CLK_NAFLL_REGION_BYTES,
    CLK_PROG_REGION_BYTES, CLK_VF_POINT_REGION_BYTES,
};
use super::super::gp100_pmu_tables::Vbios;
use super::super::gp100_pmu_therm_groups;
use super::super::gp100_pmu_upload::{plan_for, P100UploadReadiness};
use super::super::gp100_pmu_volt_groups::{
    self, emit_volt_device_window, emit_volt_policy_window, emit_volt_rail_window,
    LayoutProvenance, P100Shape,
};
use super::super::gp100_pmu_volt_therm_clk;
use super::super::gp100_secure_boot::card::{with_start_keeping, Card, Wrong, RAILS_AT_REST};
use super::super::gp100_secure_boot::memory::SURFACE_VA;
use super::super::gp100_secure_boot::{self, stop};
use super::super::gp100_vbios_tables::{Gp100Rom, Gp100Tables};
use super::super::rom_bit;

fn parse(image: &super::super::gp100_vbios_tables::fixture::Image) -> Gp100Tables<'_> {
    let rom = Gp100Rom::new(&image.rom).expect("fixture BIT tokens");
    Gp100Tables::from_rom(&rom).expect("synthetic P100 shape parses")
}

fn surface_bytes(card: &Card, offset: u32, len: usize) -> Vec<u8> {
    assert_eq!(len % 4, 0);
    let mut out = vec![0u8; len];
    let base = card.translate(SURFACE_VA + u64::from(offset));
    for (index, chunk) in out.chunks_mut(4).enumerate() {
        let word = card.word(base + 4 * index as u64);
        chunk.copy_from_slice(&word.to_le_bytes());
    }
    out
}

fn expected_step(stock: u8) -> (u8, u8, Option<u8>) {
    let spec = plan_for(stock).unwrap();
    (spec.unit, spec.function, spec.class)
}

#[test]
fn upload_sends_the_proven_steps_in_stock_order_and_writes_the_windows() {
    for (stride, shape) in [(34u8, P100Shape::Image41), (42u8, P100Shape::Image4d)] {
        assert_eq!(shape.controller_stride(), stride);
        let image = clk_image(stride);
        let tables = parse(&image);
        let provenance = LayoutProvenance::p100(&tables).expect("production provenance");
        assert_eq!(provenance.shape(), Some(shape));
        let bit = rom_bit::locate_validated(&image.rom).expect("BIT header");
        let vb = Vbios::new(&image.rom, bit as u32, 0, 0).expect("BIT P v2");
        let therm_provenance =
            gp100_pmu_therm_groups::LayoutProvenance::p100(&tables).expect("THERM provenance");

        let mut card = Card::new();
        card.pmu_memory_bytes = 0x1000;
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok());
            let start_requests = card.requests.len();
            assert_eq!(start_requests, 3, "region, FECS and GPCCS");
            let stores = card.stores.len();
            let mut buffer = vec![0u8; BUFFER_BYTES];
            let uploaded =
                upload_volt_tables(session, transport, card, &image.rom, &tables, &mut buffer);
            assert_eq!(uploaded, Ok(()), "stride {stride}");
            assert!(card.stores.len() > stores, "surface writes happened");

            let requests = &card.requests[start_requests..];
            assert_eq!(requests.len(), STEPS.len());
            for ((unit, function, parameter, _flag), stock) in requests.iter().zip(STEPS) {
                let (expected_unit, expected_function, expected_class) = expected_step(stock);
                assert_eq!(*unit, expected_unit, "stock #{stock} unit");
                assert_eq!(*function, expected_function, "stock #{stock} function");
                if let Some(expected_class) = expected_class {
                    assert_eq!(
                        *parameter & 0xff,
                        u32::from(expected_class),
                        "stock #{stock} class"
                    );
                } else if stock == GPIO_PIN_STOCK {
                    assert_eq!(*parameter & 0xff, 0x20, "stock #16 pin count");
                } else if stock == 35 {
                    assert_eq!(*parameter, 2, "CLK_LOAD VIN feature");
                } else if stock == 36 {
                    assert_eq!(*parameter, 4, "CLK_LOAD average feature");
                } else if matches!(stock, 28 | 29 | 38) {
                    assert_eq!(*parameter, 1, "stock #{stock} active flag");
                } else {
                    assert_eq!(*parameter, 0, "stock #{stock} has no class");
                }
            }
            // #16 is sent once; THERM #23/#25/#26/#28/#29 (5), CLK
            // #30..#37 (8), PERF #1..#4 + #38 (5) and VOLT #17..#20 (4).
            assert_eq!(
                requests.iter().filter(|(unit, ..)| *unit == 0x18).count(),
                1
            );
            assert_eq!(
                requests.iter().filter(|(unit, ..)| *unit == 0x14).count(),
                5
            );
            assert_eq!(
                requests.iter().filter(|(unit, ..)| *unit == 0x0d).count(),
                8
            );
            assert_eq!(
                requests.iter().filter(|(unit, ..)| *unit == 0x13).count(),
                5
            );
            assert_eq!(
                requests.iter().filter(|(unit, ..)| *unit == 0x0e).count(),
                4
            );
            assert!(STEPS.contains(&GPIO_PIN_STOCK));
            let mut readiness = P100UploadReadiness::new();
            for stock in 1..=4u8 {
                assert_eq!(readiness.mark(stock), Ok(()));
            }
            assert_eq!(
                readiness.ready_for(17),
                Err(gp100_pmu_upload::Refusal::NotReady(
                    gp100_pmu_upload::NotReady::UploadStep(gp100_pmu_upload::UploadStep::new(
                        GPIO_PIN_STOCK
                    ))
                )),
                "the production plan still requires #16"
            );
            assert_eq!(readiness.mark(GPIO_PIN_STOCK), Ok(()));
            assert_eq!(readiness.ready_for(17), Ok(()));

            // The surfaces hold the exact encoder output for every SET step.
            for stock in [1u8, 2, 3, 4] {
                let spec = plan_for(stock).unwrap();
                let region = spec.set_region.unwrap() as usize;
                let mut expected = vec![0u8; region];
                assert_eq!(
                    gp100_pmu_upload::emit_set_payload(&vb, stock, &mut |at, byte| {
                        expected[at as usize] = byte;
                    }),
                    Ok(())
                );
                assert_eq!(
                    surface_bytes(card, spec.set_surface.unwrap(), region),
                    expected,
                    "PERF stock #{stock}"
                );
            }
            for (stock, offset, region) in [
                (
                    17u8,
                    plan_for(17).unwrap().set_surface.unwrap(),
                    gp100_pmu_volt_groups::VOLT_DEVICE_REGION_BYTES,
                ),
                (
                    18,
                    plan_for(18).unwrap().set_surface.unwrap(),
                    gp100_pmu_volt_groups::VOLT_RAIL_REGION_BYTES,
                ),
                (
                    19,
                    plan_for(19).unwrap().set_surface.unwrap(),
                    gp100_pmu_volt_groups::VOLT_POLICY_REGION_BYTES,
                ),
            ] {
                let mut expected = vec![0u8; region];
                match stock {
                    17 => emit_volt_device_window(&tables, provenance, &mut expected).unwrap(),
                    18 => emit_volt_rail_window(&tables, provenance, &mut expected).unwrap(),
                    19 => emit_volt_policy_window(&tables, provenance, &mut expected).unwrap(),
                    _ => unreachable!(),
                }
                assert_eq!(
                    surface_bytes(card, offset, region),
                    expected,
                    "VOLT stock #{stock}"
                );
            }
            for (stock, offset, region) in [
                (
                    25u8,
                    plan_for(25).unwrap().set_surface.unwrap(),
                    gp100_pmu_therm_groups::THERM_DEVICE_REGION_BYTES,
                ),
                (
                    26,
                    plan_for(26).unwrap().set_surface.unwrap(),
                    gp100_pmu_therm_groups::THERM_CHANNEL_REGION_BYTES,
                ),
            ] {
                let mut expected = vec![0u8; region];
                match stock {
                    25 => gp100_pmu_therm_groups::emit_therm_device_window(
                        &tables,
                        therm_provenance,
                        &mut expected,
                    )
                    .unwrap(),
                    26 => gp100_pmu_therm_groups::emit_therm_channel_window(
                        &tables,
                        therm_provenance,
                        &mut expected,
                    )
                    .unwrap(),
                    _ => unreachable!(),
                }
                assert_eq!(
                    surface_bytes(card, offset, region),
                    expected,
                    "THERM stock #{stock}"
                );
            }
            let clk_provenance =
                gp100_pmu_clk_groups::LayoutProvenance::p100(&tables).expect("CLK provenance");
            let mut calibration = [AdcCalibration {
                device_id: 0,
                word_18: 0,
                word_1c: 0,
            }; CLK_ADC_VIN_COUNT];
            for (slot, vin) in tables.clocks().vins.vins().enumerate() {
                calibration[slot].device_id = vin.device_id;
            }
            for (stock, offset, region) in [
                (
                    30u8,
                    plan_for(30).unwrap().set_surface.unwrap(),
                    CLK_DOMAIN_REGION_BYTES,
                ),
                (
                    31,
                    plan_for(31).unwrap().set_surface.unwrap(),
                    CLK_PROG_REGION_BYTES,
                ),
                (
                    32,
                    plan_for(32).unwrap().set_surface.unwrap(),
                    CLK_ADC_VIN_REGION_BYTES,
                ),
                (
                    33,
                    plan_for(33).unwrap().set_surface.unwrap(),
                    CLK_NAFLL_REGION_BYTES,
                ),
                (
                    34,
                    plan_for(34).unwrap().set_surface.unwrap(),
                    CLK_VF_POINT_REGION_BYTES,
                ),
                (
                    37,
                    plan_for(37).unwrap().set_surface.unwrap(),
                    CLK_FREQ_CONTROL_REGION_BYTES,
                ),
            ] {
                let mut expected = vec![0u8; region];
                match stock {
                    30 => gp100_pmu_clk_groups::emit_clk_domain_window(
                        &tables,
                        clk_provenance,
                        &mut expected,
                    )
                    .unwrap(),
                    31 => gp100_pmu_clk_groups::emit_clk_prog_window(
                        &tables,
                        clk_provenance,
                        &mut expected,
                    )
                    .unwrap(),
                    32 => gp100_pmu_clk_groups::emit_clk_adc_vin_window(
                        &tables,
                        &calibration,
                        clk_provenance,
                        &mut expected,
                    )
                    .unwrap(),
                    33 => gp100_pmu_clk_groups::emit_clk_nafll_window(
                        &tables,
                        clk_provenance,
                        &mut expected,
                    )
                    .unwrap(),
                    34 => gp100_pmu_clk_groups::emit_clk_vf_point_window(
                        &tables,
                        clk_provenance,
                        &mut expected,
                    )
                    .unwrap(),
                    37 => gp100_pmu_clk_groups::emit_clk_freq_control_window(
                        &tables,
                        clk_provenance,
                        &mut expected,
                    )
                    .unwrap(),
                    _ => unreachable!(),
                }
                assert_eq!(
                    surface_bytes(card, offset, region),
                    expected,
                    "CLK stock #{stock}"
                );
            }

            // The plan's next step (read-only boot snapshot) proceeds after
            // the upload: both rails and the four report clocks answer.
            let snapshot =
                read_boot_snapshot(session, transport, card).expect("boot snapshot after upload");
            assert_eq!(snapshot.rails_uv, RAILS_AT_REST);
            assert_eq!(snapshot.clocks_khz, card.survey_clocks_khz);

            transport.shut_down();
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            card.assert_restored();
        });
    }
}

#[test]
fn readiness_allows_table_setup_required_only_after_the_upload_experiment() {
    let mut card = Card::new();
    with_start_keeping(&mut card, |_card, session, unload, transport, result| {
        assert!(result.is_ok());
        // Default path unchanged: `TableSetup::Required` is refused before
        // any request when the upload experiment did not run.
        assert_eq!(
            readiness_parts(session, transport, TableSetup::Required),
            Err(MoveNotReady::TableEncoders)
        );
        assert_eq!(
            readiness_parts_uploaded(session, transport, TableSetup::Required, false),
            Err(MoveNotReady::TableEncoders)
        );
        assert_eq!(
            readiness_parts_uploaded(session, transport, TableSetup::Required, true),
            Ok(())
        );
        assert_eq!(
            readiness_parts_uploaded(session, transport, TableSetup::None, false),
            Ok(())
        );
        transport.shut_down();
        assert_eq!(stop(_card, session, Some(unload)), Ok(()));
    });
}

#[test]
fn upload_refuses_a_non_proven_shape_before_any_request() {
    let image = {
        let mut image = clk_image(42);
        // Differing policy settle word: parses and validates generically,
        // refused by the production shape check.
        let policy =
            u32::from_le_bytes(image.rom[0x140 + 0x70..0x140 + 0x74].try_into().unwrap()) as usize;
        image.rom[policy + 5 + 5..policy + 5 + 7].copy_from_slice(&64u16.to_le_bytes());
        image
    };
    let tables = parse(&image);
    assert_eq!(
        LayoutProvenance::p100(&tables),
        Err(gp100_pmu_volt_therm_clk::Refusal::VoltShapeMismatch)
    );
    let mut card = Card::new();
    card.pmu_memory_bytes = 0x1000;
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let requests = card.requests.len();
        let stores = card.stores.len();
        let mut buffer = vec![0u8; BUFFER_BYTES];
        assert_eq!(
            upload_volt_tables(session, transport, card, &image.rom, &tables, &mut buffer),
            Err(UploadError::Provenance {
                stock: 0,
                refusal: gp100_pmu_volt_therm_clk::Refusal::VoltShapeMismatch,
            })
        );
        assert_eq!(card.requests.len(), requests);
        assert_eq!(card.stores.len(), stores);
        assert!(transport.is_ready());
        assert!(!session.distrusted());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn upload_refuses_a_non_proven_therm_shape_before_any_request() {
    // A channel header that parses generically but differs from the captured
    // P100 THERM layout refuses the THERM provenance before any request.
    let mut image = clk_image(42);
    let channels =
        u32::from_le_bytes(image.rom[0x140 + 0x48..0x140 + 0x4c].try_into().unwrap()) as usize;
    image.rom[channels + 8] = 0;
    let tables = parse(&image);
    assert_eq!(
        gp100_pmu_therm_groups::LayoutProvenance::p100(&tables),
        Err(gp100_pmu_volt_therm_clk::Refusal::ThermShapeMismatch)
    );
    let mut card = Card::new();
    card.pmu_memory_bytes = 0x1000;
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let requests = card.requests.len();
        let stores = card.stores.len();
        let mut buffer = vec![0u8; BUFFER_BYTES];
        assert_eq!(
            upload_volt_tables(session, transport, card, &image.rom, &tables, &mut buffer),
            Err(UploadError::Provenance {
                stock: 0,
                refusal: gp100_pmu_volt_therm_clk::Refusal::ThermShapeMismatch,
            })
        );
        assert_eq!(card.requests.len(), requests);
        assert_eq!(card.stores.len(), stores);
        assert!(transport.is_ready());
        assert!(!session.distrusted());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });

    // A GPU device row with nonzero extended bytes is outside the captured
    // three-byte shape and refuses the same way.
    let mut image = clk_image(42);
    let devices =
        u32::from_le_bytes(image.rom[0x140 + 0x14..0x140 + 0x18].try_into().unwrap()) as usize;
    image.rom[devices + 4 + 2] = 1;
    let tables = parse(&image);
    assert_eq!(
        gp100_pmu_therm_groups::LayoutProvenance::p100(&tables),
        Err(gp100_pmu_volt_therm_clk::Refusal::ThermDeviceRow(0))
    );
}

#[test]
fn upload_therm_and_perf_rpc_failure_fails_the_session_closed_without_later_requests() {
    let image = clk_image(42);
    let tables = parse(&image);
    for stock in [23u8, 25, 26, 28, 29, 38] {
        let position = STEPS.iter().position(|&step| step == stock).unwrap();
        let mut card = Card::with(Wrong::Refuses(3 + position));
        card.pmu_memory_bytes = 0x1000;
        with_start_keeping(&mut card, |card, session, unload, transport, result| {
            assert!(result.is_ok(), "stock #{stock}");
            let mut buffer = vec![0u8; BUFFER_BYTES];
            assert_eq!(
                upload_volt_tables(session, transport, card, &image.rom, &tables, &mut buffer),
                Err(UploadError::GroupSet {
                    stock,
                    error: gp100_secure_boot::Error::PmuFirmware,
                }),
                "stock #{stock}"
            );
            assert_eq!(
                card.requests.len(),
                3 + position + 1,
                "only the requests through #{stock} reached the PMU"
            );
            assert!(!transport.is_ready(), "stock #{stock}");
            assert!(session.distrusted(), "stock #{stock}");
            assert!(!session.pmu_runs(), "stock #{stock}");
            transport.shut_down();
            assert_eq!(stop(card, session, Some(unload)), Ok(()));
            card.assert_restored();
        });
    }
}

#[test]
fn upload_refuses_a_short_buffer_and_unusable_guard_before_any_request() {
    let image = clk_image(42);
    let tables = parse(&image);
    let mut card = Card::new();
    card.pmu_memory_bytes = 0x1000;
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let requests = card.requests.len();
        let mut short = vec![0u8; BUFFER_BYTES - 4];
        assert_eq!(
            upload_volt_tables(session, transport, card, &image.rom, &tables, &mut short),
            Err(UploadError::Buffer {
                stock: 0,
                need: BUFFER_BYTES,
                got: BUFFER_BYTES - 4,
            })
        );
        assert_eq!(card.requests.len(), requests);
        assert!(transport.is_ready());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });

    // A rail boot voltage above the device maximum cannot form a guard.
    let mut bad_image = clk_image(42);
    let rails = u32::from_le_bytes(
        bad_image.rom[0x140 + 0x68..0x140 + 0x6c]
            .try_into()
            .unwrap(),
    ) as usize;
    bad_image.rom[rails + 5..rails + 9].copy_from_slice(&1_500_000u32.to_le_bytes());
    let bad_tables = parse(&bad_image);
    let mut card = Card::new();
    card.pmu_memory_bytes = 0x1000;
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let requests = card.requests.len();
        let mut buffer = vec![0u8; BUFFER_BYTES];
        assert_eq!(
            upload_volt_tables(
                session,
                transport,
                card,
                &bad_image.rom,
                &bad_tables,
                &mut buffer
            ),
            Err(UploadError::Guard)
        );
        assert_eq!(card.requests.len(), requests);
        assert!(transport.is_ready());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn upload_set_failure_fails_the_session_closed_without_later_requests() {
    let image = clk_image(42);
    let tables = parse(&image);
    let mut card = Card::with(Wrong::Refuses(3));
    card.pmu_memory_bytes = 0x1000;
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut buffer = vec![0u8; BUFFER_BYTES];
        assert_eq!(
            upload_volt_tables(session, transport, card, &image.rom, &tables, &mut buffer),
            Err(UploadError::GroupSet {
                stock: 1,
                error: gp100_secure_boot::Error::PmuFirmware,
            })
        );
        assert_eq!(
            card.requests.len(),
            4,
            "only the first upload SET reached the PMU"
        );
        assert!(!transport.is_ready());
        assert!(session.distrusted());
        assert!(!session.pmu_runs());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn upload_surface_write_failure_fails_the_session_closed_before_any_set() {
    let image = clk_image(42);
    let tables = parse(&image);
    let mut card = Card::new();
    card.pmu_memory_bytes = 0x1000;
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let requests = card.requests.len();
        let surface = plan_for(1).unwrap().set_surface.unwrap();
        card.stuck = Some(card.translate(SURFACE_VA + u64::from(surface)));
        let mut buffer = vec![0u8; BUFFER_BYTES];
        assert_eq!(
            upload_volt_tables(session, transport, card, &image.rom, &tables, &mut buffer),
            Err(UploadError::Surface {
                stock: 1,
                error: gp100_secure_boot::Error::Memory,
            })
        );
        assert_eq!(card.requests.len(), requests, "no SET reached the PMU");
        assert!(!transport.is_ready());
        assert!(session.distrusted());
        assert!(!session.pmu_runs());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn upload_clk_load_failure_fails_the_session_closed_without_later_requests() {
    let image = clk_image(42);
    let tables = parse(&image);
    // The signed start sends three requests; `#35` is at its `STEPS`
    // position plus those three, so the refusal lands on the `#35` RPC.
    let clk_load = 3 + STEPS.iter().position(|&stock| stock == 35).unwrap();
    let mut card = Card::with(Wrong::Refuses(clk_load));
    card.pmu_memory_bytes = 0x1000;
    with_start_keeping(&mut card, |card, session, unload, transport, result| {
        assert!(result.is_ok());
        let mut buffer = vec![0u8; BUFFER_BYTES];
        assert_eq!(
            upload_volt_tables(session, transport, card, &image.rom, &tables, &mut buffer),
            Err(UploadError::ClkLoad {
                stock: 35,
                error: gp100_secure_boot::Error::PmuFirmware,
            })
        );
        assert_eq!(
            card.requests.len(),
            3 + STEPS.iter().position(|&stock| stock == 35).unwrap() + 1,
            "only the requests through #35 reached the PMU"
        );
        assert!(!transport.is_ready());
        assert!(session.distrusted());
        assert!(!session.pmu_runs());
        transport.shut_down();
        assert_eq!(stop(card, session, Some(unload)), Ok(()));
        card.assert_restored();
    });
}

#[test]
fn upload_error_codes_and_notes_are_stable() {
    assert_eq!(
        UploadError::Provenance {
            stock: 17,
            refusal: gp100_pmu_volt_therm_clk::Refusal::VoltShapeMismatch,
        }
        .code(),
        1
    );
    assert_eq!(UploadError::Vbios.code(), 1);
    assert_eq!(
        UploadError::Plan {
            stock: 2,
            refusal: gp100_pmu_upload::Refusal::MalformedTables { stock: 2 },
        }
        .code(),
        2
    );
    assert_eq!(
        UploadError::Buffer {
            stock: 17,
            need: 1,
            got: 0,
        }
        .code(),
        3
    );
    assert_eq!(UploadError::Guard.code(), 4);
    assert_eq!(
        UploadError::Surface {
            stock: 1,
            error: gp100_secure_boot::Error::Memory,
        }
        .code(),
        5
    );
    assert_eq!(
        UploadError::GroupSet {
            stock: 1,
            error: gp100_secure_boot::Error::PmuFirmware,
        }
        .note(),
        (1 << 8) | 6
    );
    assert_eq!(
        UploadError::VoltLoad {
            error: gp100_secure_boot::Error::Timeout,
        }
        .note(),
        (20 << 8) | 7
    );
    assert_eq!(
        UploadError::ClkLoad {
            stock: 35,
            error: gp100_secure_boot::Error::PmuFirmware,
        }
        .note(),
        (35 << 8) | 8
    );
    assert_eq!(
        UploadError::ClkLoad {
            stock: 36,
            error: gp100_secure_boot::Error::Timeout,
        }
        .note(),
        (36 << 8) | 8
    );
    for stock in [16u8, 23, 25, 26, 28, 29, 38] {
        assert_eq!(
            UploadError::GroupSet {
                stock,
                error: gp100_secure_boot::Error::PmuFirmware,
            }
            .note(),
            (u32::from(stock) << 8) | 6,
            "stock #{stock} SET/RPC request failure"
        );
    }
}

/*
 * swarmit_nsc_0.12.0.ld — the SwarmIT 0.12.0 bootloader's non-secure-callable
 * entry points, for sandbox images on DotBot v3.
 *
 * Generated from DotBot-firmware 1.26.0's apps-sandbox/cmse_implib.a
 * (sha256 88e782c809e78e9e...), which swarmit 0.12.0 produces: each entry is
 * an SG veneer in the bootloader's NSC window (0xFF00..0xFFFF). The low bit
 * marks a Thumb target. A direct call links to exactly the same BL/B.W as
 * against the .a (checked with objdump).
 *
 * These addresses belong to ONE bootloader build. A robot reflashed with
 * another swarmit release needs the table regenerated from that release's
 * cmse_implib.a:
 *   arm-zephyr-eabi-readelf -sW cmse_implib.a | awk '$4=="FUNC" && $7=="ABS"'
 * and the call signatures checked against swarmit's
 * device/bootloader/Source/cmse_implib.h (see swarmit.h here).
 */
swarmit_read_rng                     = 0x0000ff01;
swarmit_read_device_id               = 0x0000ff09;
swarmit_keep_alive                   = 0x0000ff11;
swarmit_send_data_packet             = 0x0000ff19;
swarmit_localization_get_raw_counts  = 0x0000ff21;
swarmit_send_raw_data                = 0x0000ff29;
swarmit_log_data                     = 0x0000ff31;
swarmit_saadc_read                   = 0x0000ff39;
swarmit_get_battery_level            = 0x0000ff41;
swarmit_localization_get_fix         = 0x0000ff49;
swarmit_localization_handle_isr      = 0x0000ff51;
swarmit_localization_get_lines       = 0x0000ff59;
swarmit_init_rng                     = 0x0000ff61;
swarmit_localization_get_position    = 0x0000ff69;
swarmit_get_min_tx_interval_us       = 0x0000ff71;
swarmit_ipc_isr                      = 0x0000ff79;

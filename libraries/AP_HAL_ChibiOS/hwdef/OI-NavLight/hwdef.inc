# OI-FLASH DroneCAN wingtip nav lights (Overhead-Intelligence/pcb-wingtip-led: W v1a, GW and RW
# v1b and v1c), Overhead Intelligence. Same MCU, 32.768 kHz LSE, CAN pins (PA11/PA12), ACT LED
# (PA15, active low) and debug UART (PB6/PB7 on TP6/TP7) as the TBS-L431 CAN node, so its board
# file, board id (5252) and bootloader are reused.
include ../TBS-L431/hwdef.inc
USE_BOOTLOADER_FROM_BOARD TBS-L431

# LED driver enable (v1 boards): ILD6150 PWM pin. Off at boot (R2 also holds it low while the MCU is in reset).
# The v1b boards (OI-NavLight-2) undefine PA0 and use PA4 + PA5 instead.
PA0 NAVLED_EN OUTPUT LOW GPIO(50)

# DroneCAN hardpoint commands reach navlight.cpp through AP_Periph's relay message handler
define AP_PERIPH_RELAY_ENABLED 1
define AP_RELAY_ENABLED 1

# ------------------ CAN ----------------------------------
# CAN_BAUDRATE defaults to 500000, the SkyLord CAN bus the lights sit on (a saved value still
# wins). Application only: the TBS-L431 bootloader always runs CAN at 1 Mbit/s (AP_Periph hands
# it the node id and file, not the bus speed), so a CAN update or a recovery needs a 1 Mbit/s
# bus; on a 500 kbit/s bus use a bench bus or SWD.
define AP_PERIPH_CAN_BAUDRATE_DEFAULT 500000

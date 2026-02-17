# SEAM-BP Hardware Setup Guide

## Overview

This guide covers the hardware setup for the SEAM-BP monitoring system. The device uses two main sensors:

1. MAX86174A - Optical PPG sensor for pulse detection and blood volume measurements
2. ADS1293 - 3-channel ECG analog front end for heart electrical activity

 Required Components

| Component | Description | Interface |
|-----------|-------------|-----------|
| ESP32-S3 | Main microcontroller (Adafruit Feather) | - |
| ADS1293 | 3-channel ECG analog front end | SPI |
| MAX86174A | Optical PPG sensor with integrated LEDs | I2C |
| MAX17048 | LiPo battery fuel gauge (optional) | I2C |

### Supporting Components

| Component | Purpose |
|-----------|---------|
| ECG electrodes | 3 or 5 lead electrode patches |
| PPG optical module | Housing with LEDs and photodiodes |
| LiPo battery | Power source (3.7V nominal) |
| 0.1uF capacitors | Bypass/decoupling |
| 4.7k resistors | I2C pull-ups |

---

# Part 1: ECG Sensor (ADS1293)

## About the ADS1293

The ADS1293 is a low-power, 3-channel, 24-bit analog front end specifically designed for ECG applications. It includes:

- 3 differential input channels
- Integrated right-leg drive (RLD) amplifier
- Programmable gain amplifiers (PGA)
- Flexible routing between inputs and channels
- SPI digital interface
- Data ready interrupt output

## Pin Connections

### SPI Interface

| ESP32-S3 Pin | ADS1293 Pin | Description |
|--------------|-------------|-------------|
| GPIO 36 | SCLK | SPI Clock |
| GPIO 35 | MOSI/DIN | SPI Data In (to ADS1293) |
| GPIO 37 | MISO/DOUT | SPI Data Out (from ADS1293) |
| GPIO 5 | CSB | Chip Select (active LOW) |
| GPIO 6 | DRDY | Data Ready (active LOW) |

### Power Connections

| Pin | Voltage | Notes |
|-----|---------|-------|
| AVDD | 3.3V | Analog supply |
| DVDD | 1.8V or 3.3V | Digital supply (check your module) |
| AGND | Ground | Analog ground |
| DGND | Ground | Digital ground |

### Electrode Connections

The ADS1293 has multiple input pins for flexible electrode configurations:

| Pin | Typical Use (3-Lead) |
|-----|---------------------|
| IN1 | Right Arm (RA) |
| IN2 | Left Arm (LA) |
| IN3 | Left Leg (LL) |
| IN4 | Reference/RLD output |

## Hardware Assembly

### Step 1: Power Supply

1. Connect AVDD to a clean 3.3V supply. The analog supply is sensitive to noise, so use a dedicated LDO if possible.

2. Connect DVDD according to your module specifications (usually 1.8V or 3.3V).

3. Keep analog and digital grounds connected at a single point near the chip to minimize ground loops.

4. Add 0.1uF and 10uF bypass capacitors close to each power pin.

### Step 2: SPI Wiring

1. Connect the SPI pins as listed above. Keep wires short (under 5cm if possible).

2. The CSB (Chip Select) pin is directly controlled by the driver. Connect it to GPIO 5.

3. The DRDY pin signals when new data is available. Connect it to GPIO 6. The code uses this as an interrupt input.

4. SPI clock frequency is typically 1-4 MHz. The ESP32-S3 handles this automatically.

### Step 3: Electrode Input Wiring

1. For a basic 3-lead configuration:
   - IN1 connects to Right Arm electrode
   - IN2 connects to Left Arm electrode  
   - IN3 connects to Left Leg electrode

2. Add input protection resistors (10k to 100k ohms) in series with each electrode input. This protects the chip from static discharge and defibrillator events.

3. The RLD (Right Leg Drive) output can optionally be connected to IN4 and routed to a fourth electrode to reduce common-mode noise.

### Step 4: Signal Conditioning

1. Each electrode lead should have a high-value resistor (around 10M ohms) to ground for input bias current return path.

2. Consider adding EMI filtering (ferrite beads or RC filters) on the electrode inputs if operating in a noisy environment.

## Sensor Configuration

The driver configures the ADS1293 with these settings:

### Sampling Rate
- Output data rate: 400 Hz
- Internally uses sigma-delta modulation at 102.4 kHz
- Decimation ratios: R1=4, R2=5, R3 set for final 400 Hz

### Channel Configuration
- Channel 1: Configured for Lead I (RA to LA)
- Channel 2: Configured for Lead II (RA to LL)
- Channel 3: Available for Lead III or other configurations
- Gain: 8x on all channels

### Additional Settings
- Common mode detection: Enabled
- AFE (Analog Front End): Active
- RLD (Right Leg Drive): Enabled

## Troubleshooting

### No ECG Signal

1. Check electrode contact. Poor skin contact is the most common issue. Use electrode gel or prep pads.

2. Verify SPI communication. The DRDY pin should toggle at the sampling rate when data is available.

3. Check the CSB pin is being driven LOW during SPI transactions.

4. Measure voltages at AVDD and DVDD to ensure proper power.

### Noisy Signal

1. Improve electrode contact. Remove hair, clean skin with alcohol, use fresh electrodes.

2. Check for ground loops. Make sure analog and digital grounds are properly connected.

3. Keep electrode wires away from power cables and switching supplies.

4. Add shielding around electrode cables if necessary.

5. Verify RLD is enabled and connected. This helps cancel common-mode interference.

### DRDY Pin Not Toggling

1. The chip may not be configured properly. Check that applyGlobalConfig(Start) is called after setup.

2. Verify power is present on both AVDD and DVDD.

3. Check that the CSB pin is HIGH (inactive) when not in a transaction. It should only go LOW during SPI communication.

---

# Part 2: PPG Sensor (MAX86174A)

## About the MAX86174A

The MAX86174A is an optical pulse oximeter and heart rate sensor. It includes:

- Multi-channel LED drivers (up to 4 LEDs)
- Two photodiode inputs with integrated AFE
- 20-bit ADC resolution
- Programmable LED current and timing
- I2C digital interface
- Integrated FIFO buffer

## Pin Connections

### I2C Interface

| ESP32-S3 Pin | MAX86174A Pin | Description |
|--------------|---------------|-------------|
| GPIO 21 (default SDA) | SDA | I2C Data Line |
| GPIO 22 (default SCL) | SCL | I2C Clock Line |
| GPIO 5 | I2C_EN | I2C Enable (active HIGH) |
| GPIO 18 | AFESEL | Address Select Pin |

### Power Connections

| Pin | Voltage | Notes |
|-----|---------|-------|
| VDD | 1.8V | Core supply voltage |
| VLED | 3.3V or 5V | LED driver supply |
| GND | Ground | Common ground |

## I2C Address

The I2C address is set by the AFESEL pin:

| AFESEL State | I2C Address (7-bit) |
|--------------|---------------------|
| LOW (GND) | 0x6A |
| HIGH (VDD) | 0x6B |

This project uses AFESEL = LOW, so the address is 0x6A.

## Hardware Assembly

### Step 1: Power Supply

1. Connect VDD to 1.8V. If your board only has 3.3V, use an LDO regulator to step down.

2. Connect VLED to 3.3V for typical green/red LEDs. Check your specific LED forward voltage requirements.

3. Add 0.1uF bypass capacitors close to VDD and VLED pins.

### Step 2: I2C Wiring

1. Connect SDA and SCL to the ESP32-S3 default I2C pins (GPIO 21 and 22).

2. Add 4.7k ohm pull-up resistors on both lines to 3.3V. Some modules include these already.

3. Keep I2C wires under 10cm for reliable 400kHz operation.

### Step 3: Control Pins

1. Connect I2C_EN to GPIO 5. This must be HIGH before any I2C communication.

2. Connect AFESEL to GPIO 18. This is set LOW at startup to select address 0x6A.

### Step 4: Optical Module Placement

1. Position the sensor flat against skin (fingertip or wrist works best).

2. Ensure the photodiode and LEDs face the skin, not ambient light.

3. Use an opaque housing or cover to block external light.

4. Apply gentle pressure but not enough to restrict blood flow.

## Sensor Configuration

The driver configures the MAX86174A with:

### Sampling Rate
- Frame rate: 250 Hz
- Clock divider: 131 (0x83)

### LED Configuration
- LED current: approximately 25mA (register value 100)
- Both LEDA and LEDB active

### Photodiode Configuration
- Both photodiodes enabled
- Maximum integration time
- 4x sample averaging

### ADC Configuration
- Maximum ADC range
- Ambient light cancellation disabled (configurable)

## Troubleshooting

### Sensor Not Found

1. Verify power connections. Both VDD and VLED must be present.

2. Check that GPIO 5 (I2C_EN) is being driven HIGH.

3. Verify I2C pull-ups are present.

4. Run an I2C scanner to confirm address 0x6A responds.

5. Check the Part ID by reading register 0xFF. It should return 0x40 (64 decimal).

### FIFO Stuck Message

The message "FIFO stuck: A_FULL but pointers=0" indicates the sensor detected a full buffer but the pointers are invalid.

1. The driver automatically resets the FIFO when this happens.

2. If persistent, try reducing I2C speed to 100kHz.

3. Check for noise on the I2C bus.

### Weak PPG Signal

1. Improve skin contact. The sensor must be firmly against skin.

2. Increase LED current in the setup function if signal is too weak.

3. Block ambient light from reaching the sensor area.

4. Ensure the subject is still. Motion creates large artifacts.

---

# Part 3: Battery Monitor (MAX17048)

## About the MAX17048

The MAX17048 is a fuel gauge IC that monitors battery state of charge. It shares the I2C bus with the PPG sensor.

## Pin Connections

| ESP32-S3 Pin | MAX17048 Pin | Description |
|--------------|--------------|-------------|
| GPIO 21 | SDA | I2C Data (shared with PPG) |
| GPIO 22 | SCL | I2C Clock (shared with PPG) |
| - | VDD | Battery positive terminal |
| - | GND | Battery negative terminal |

The I2C address is fixed at 0x36.

## Configuration

The driver automatically checks for the MAX17048 at startup. If found, battery percentage is periodically read and can be transmitted over UART.

No additional configuration is needed. Just connect VDD to the battery positive and GND to battery negative.

---

# Part 4: Inter-Controller Communication

If using separate ESP32 modules for ECG and PPG (as in the dual-controller configuration), they communicate via UART.

## UART Connections

| Main Controller | PPG Controller | Description |
|-----------------|----------------|-------------|
| GPIO 38 | TX | Data from PPG to Main |
| GPIO 39 | RX | Data from Main to PPG |
| GND | GND | Common ground |

## UART Configuration

- Baud rate: 460800
- Data bits: 8
- Stop bits: 1
- Parity: None

## Handshake Protocol

1. Main controller sends 'r' (request) repeatedly
2. PPG controller responds with 'a' (acknowledge)
3. Main controller sends timestamp followed by newline
4. PPG controller parses timestamp and synchronizes

---

# Quick Reference

## ECG Sensor (ADS1293)

| Parameter | Value |
|-----------|-------|
| Interface | SPI |
| SPI Clock | GPIO 36 |
| SPI MOSI | GPIO 35 |
| SPI MISO | GPIO 37 |
| Chip Select | GPIO 5 |
| Data Ready | GPIO 6 |
| Sample Rate | 400 Hz |
| Resolution | 24 bits |
| Gain | 8x |

## PPG Sensor (MAX86174A)

| Parameter | Value |
|-----------|-------|
| Interface | I2C |
| I2C Address | 0x6A |
| I2C Speed | 400 kHz |
| I2C Enable | GPIO 5 |
| AFESEL | GPIO 18 |
| Sample Rate | 250 Hz |
| Resolution | 20 bits |
| LED Current | ~25 mA |
| Core Voltage | 1.8V |
| LED Voltage | 3.3V |

## Battery Monitor (MAX17048)

| Parameter | Value |
|-----------|-------|
| Interface | I2C (shared) |
| I2C Address | 0x36 |

## UART (Inter-Controller)

| Parameter | Value |
|-----------|-------|
| Baud Rate | 460800 |
| RX Pin | GPIO 38 |
| TX Pin | GPIO 39 |

---

# Assembly Checklist

Before powering on, verify:

## ECG Sensor
- [ ] AVDD connected to 3.3V with bypass caps
- [ ] DVDD connected appropriately with bypass caps
- [ ] AGND and DGND connected to common ground
- [ ] SCLK connected to GPIO 36
- [ ] MOSI connected to GPIO 35
- [ ] MISO connected to GPIO 37
- [ ] CSB connected to GPIO 5
- [ ] DRDY connected to GPIO 6
- [ ] Electrode input protection resistors in place
- [ ] Electrodes connected to IN1, IN2, IN3

## PPG Sensor
- [ ] VDD connected to 1.8V with bypass cap
- [ ] VLED connected to 3.3V with bypass cap
- [ ] GND connected to common ground
- [ ] SDA connected to ESP32 GPIO 21
- [ ] SCL connected to ESP32 GPIO 22
- [ ] 4.7k pull-ups on SDA and SCL to 3.3V
- [ ] I2C_EN connected to GPIO 5
- [ ] AFESEL connected to GPIO 18
- [ ] Sensor positioned correctly against skin

## Battery Monitor (if used)
- [ ] VDD connected to battery positive
- [ ] GND connected to battery negative
- [ ] I2C shared with PPG sensor

## Inter-Controller UART (if using dual MCUs)
- [ ] TX from PPG controller to GPIO 38 on main
- [ ] RX from main controller to GPIO 39 on PPG
- [ ] Common ground between both controllers


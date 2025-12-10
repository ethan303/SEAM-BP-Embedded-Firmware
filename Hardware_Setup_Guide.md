# SEAM-BP Hardware/Software Setup Guide

## Overview

This guide covers the hardware and software setup for the SEAM-BP monitoring system. The device uses two main sensors:

1. MAX86174A \- Optical PPG sensor for pulse detection and blood volume measurements  
2. ADS1293      \- 3-channel ECG analog front end for heart electrical activity

Required Components

| Component | Description | Interface |
| :---- | :---- | :---- |
| ESP32-S3 | Main microcontroller (Adafruit Feather) | SPI |
| ADS1293 | 3-channel ECG analog front end | I2C |
| MAX86174A | Optical PPG sensor with integrated LEDs | I2C |

### Supporting Components

| Component | Purpose |
| :---- | :---- |
| ECG electrodes | 3 or 5 lead electrode patches |
| PPG flexible sensor board | Housing with LEDs and photodiodes |
| LiPo battery | Power source |

---

# Part 1: ECG Sensor (ADS1293)

## About the ADS1293

The ADS1293 is a low-power, 3-channel, 24-bit analog front end specifically designed for ECG applications. It includes:

- 3 differential input channels  
- Flexible routing between inputs and channels  
- SPI digital interface  
- Data ready interrupt output

## Pin Connections

### SPI Interface

| ESP32-S3 Pin | ADS1293 Pin | Description |
| :---- | :---- | :---- |
| GPIO 36 | SCLK | SPI Clock |
| GPIO 35 | MOSI/DIN | SPI Data In |
| GPIO 37 | MISO/DOUT | SPI Data Out |
| GPIO 5 | CSB | Chip Select  |
| GPIO 6 | DRDY | Data Ready  |

### Power Connections

| Pin | Voltage | Notes |
| :---- | :---- | :---- |
| AVDD | 3.3V | Analog supply |
| AGND | Ground | Analog ground |
| DGND | Ground | Digital ground |

### 

### Electrode Connections

The ADS1293 has multiple input pins for flexible electrode configurations:

| Pin | Typical Use (3-Lead) |
| :---- | :---- |
| IN1 | Right Arm (RA) |
| IN2 | Left Arm (LA) |
| IN3 | Left Leg (LL) |
| IN4 | Reference/RLD output |

## Hardware Assembly

### Step 1: Power Supply

1. Connect the microcontroller through USB-C to laptop or PC.  
     
2. Connect ground and 3v3 pins between microcontrollers and sensor boards.

.

### Step 2: SPI Wiring

1. Connect the SPI pins as listed above.  
     
2. The CSB (Chip Select) pin is directly controlled by the driver.   
     
3. The DRDY pin signals when new data is available. The code uses this as an interrupt input.  
     
4. The ESP32-S3 handles the SPI clock timing.

### Step 3: Electrode Input Wiring

1. For a basic 3-lead configuration:  
     
   - IN1 connects to Right Arm electrode  
   - IN2 connects to Left Arm electrode  
   - IN3 connects to Left Leg electrode  
2. Plug in the electrode wires into the ADS1293 jack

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
     
3. Check that the CSB pin is being driven LOW during SPI transactions.  
     
4. Measure voltages at AVDD and DVDD to ensure proper power.

      5\.   Ensure the onboard LED is blinking (toggles on every heartbeat)

### 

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
| :---- | :---- | :---- |
| GPIO 5  | GPIO 5 | I2C Enable Pin |
| GPIO 18  | GPIO 18 | AFE Select Pin |

## Hardware Assembly

### Step 1: Power Supply

1. Connect microcontroller through USB-C to laptop or PC.  
     
2. Connect ground and 3v3 pins between microcontrollers and sensor boards.

### Step 3: Control Pins

1. Connect I2C\_EN to GPIO 5\.  
     
2. Connect AFESEL to GPIO 18\. 

### Step 4: Optical Module Placement

1. Position the sensor flat against skin (fingertip works best).  
     
2. Ensure the photodiode and LEDs face the skin, not ambient light.  
     
3. Apply gentle pressure but not enough to restrict blood flow.

## Sensor Configuration

The driver configures the MAX86174A with:

### Sampling Rate

- Frame rate: 250 Hz  
- Clock divider: 131 (0x83)

### LED Configuration

- LED current: approximately 25mA (register value 100\)  
- Both LEDA and LEDB active

### Photodiode Configuration

- Both photodiodes enabled  
- Maximum integration time  
- 4x sample averaging

### ADC Configuration

- Maximum ADC range  
- Ambient light cancellation disabled (configurable)

## Troubleshooting

### FIFO Stuck Message

The message "FIFO stuck: A\_FULL but pointers=0" indicates the sensor detected a full buffer but the pointers are invalid.

1. The driver automatically resets the FIFO when this happens.  
     
2. If persistent, try reducing I2C speed to 100kHz.

### Weak PPG Signal

1. Improve skin contact. The sensor must be firmly against skin.  
     
2. Increase LED current in the setup function if signal is too weak.  
     
3. Block ambient light from reaching the sensor area.  
     
4. Ensure the subject is still. Motion creates large artifacts.

---


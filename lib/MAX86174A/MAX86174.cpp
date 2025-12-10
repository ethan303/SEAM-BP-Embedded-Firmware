#include "MAX86174A.h"

bool MAX86174::begin(TwoWire &wirePort, uint32_t i2cSpeed)
{
    pinMode(i2c_en_pin, OUTPUT);
    digitalWrite(i2c_en_pin, HIGH);

    pinMode(afesel_pin, OUTPUT);
    digitalWrite(afesel_pin, LOW); // Allows user to choose address of the heckin thingamadoodle

    _i2cPort = &Wire; // Grab which port the user wants us to use

    _i2cPort->begin();
    _i2cPort->setClock(i2cSpeed);

    _i2caddr = MAX86174_ADDRESS;

    // Step 1: Initial Communication and Verification
    // Check that a MAX86150 is connected
    auto pid = readPartID();
    if (MAX_DEBUG)
    {
        Serial.printf("Part ID Returned: %d\n", pid);
    }
    if (pid != MAX_86174_EXPECTEDPARTID)
    {

        // Error -- Part ID read from MAX86174 does not match expected part ID.
        // This may mean there is a physical connectivity problem (broken wire, unpowered, etc).
        return false;
    }
    return true;
}

uint8_t MAX86174::readPartID()
{
    return readRegister8(_i2caddr, MAX86174_PARTID_REG);
}

MAX86174::MAX86174(uint8_t i2cen, uint8_t afesel)
{
    i2c_en_pin = i2cen;
    afesel_pin = afesel;
}

void MAX86174::setup()
{


    // MAX86174_BM_MEAS_AVER
    delay(10);
    // LED 2 = L2, DRV Value = 0x1
    // LED 3 = L3, DRV Value = 0x2
    // LED 5 = L1, DRV Value = 0x0 ? 


    // LED 0 corresponds to LED 1 on the current board
    // LED 1 Corresponds to LED 2 on the current board ...
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_1, MAX86174_BM_PPG2_PWRDN);

    writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_1, 1); // Reset Device
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2, 1); // Clear Reset
    
    delay(10);
    // Clock frequency select - 250 Hz (2^15 / 83 = 250 Hz)
    writeRegister8(_i2caddr, MAX86174_FR_CLK_FRQ_SEL, 0x00);
    writeRegister8(_i2caddr, MAX86174_FR_CLK_DIVIDE_MSB, 0x00);
    writeRegister8(_i2caddr, MAX86174_FR_CLK_DIVIDE_LSB, 0x83);


    writeRegister8(_i2caddr, MAX86174_FIFO_CONFIG_2, MAX86174_BM_FIFO_FLUSH);

    // CONFIG- AMBIENT (3V3 direct powered LED) - LED3
     writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2, MAX86174_BM_MEAS1_EN + MAX86174_BM_MEAS2_EN);     // Enable Measurement 1 and Measurement 2
     writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3, MAX86174_BM_ALC_DISABLE);
     
     writeRegister8(_i2caddr, MAX86174_MEAS1_SEL, 0x01);                           // AMB[6] = 0 | DRVa[1:0] = b'10 = 0x2
     writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_1, (0x2 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
     writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_2, (1 << 4) + (3 <<2) + 3);                 // Range (RGE)
     writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
     writeRegister8(_i2caddr, MAX86174_MEAS1_LEDA_CURRENT,  100); // 25 Milliamps with range set to 1 (AND THIS TO 100)
     writeRegister8(_i2caddr, MAX86174_MEAS1_LEDB_CURRENT, 100);

     
    // CONFIG- LED Enable (Header LED) (BOARD 1)
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2, MAX86174_BM_MEAS1_EN ); // Enable Measurement 1
    // writeRegister8(_i2caddr, MAX86174_MEAS1_SEL,  (2<<2) + 3); // AMB = 0, DRVa = 0
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_1, (0x2 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    // writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
    // writeRegister8(_i2caddr, MAX86174_MEAS1_LEDA_CURRENT,  100); // 25 Milliamps with range set to 1 (AND THIS TO 100)
    // writeRegister8(_i2caddr, MAX86174_MEAS1_LEDB_CURRENT, 100);

    // CONFIG- LED Enable (Header LED) (BOARD 2) - LED2
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2, MAX86174_BM_MEAS2_EN);       // Enable Measurement 2
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3, MAX86174_BM_ALC_DISABLE);

    writeRegister8(_i2caddr, MAX86174_MEAS2_SEL,  0x2);                            // AMB = 0, DRVa = 0x1 (LED2)
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_1, (0x2 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
    writeRegister8(_i2caddr, MAX86174_MEAS2_LEDA_CURRENT,  100); // 25 Milliamps with range set to 1 (AND THIS TO 100)
    writeRegister8(_i2caddr, MAX86174_MEAS2_LEDB_CURRENT, 100);
    

    // CONFIG - LED Enable LED5 on Measurement 3
   // writeRegister8(_i2caddr, MAX86174_MEAS4_SEL,  0x00);                            // AMB = 0, DRVa = 0x0 (LED5)
   // writeRegister8(_i2caddr, MAX86174_MEAS4_CONFIG_1, (0x2 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
   // writeRegister8(_i2caddr, MAX86174_MEAS4_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
   // writeRegister8(_i2caddr, MAX86174_MEAS4_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
   // writeRegister8(_i2caddr, MAX86174_MEAS4_LEDA_CURRENT, 100); // 25 Milliamps with range set to 1 (AND THIS TO 100)
   // writeRegister8(_i2caddr, MAX86174_MEAS4_LEDB_CURRENT, 100);

    // Check which LEDs are receiving power
   // auto status2 = readRegister8(_i2caddr, MAX86174_STATUS_2);
   // Serial.printf("Status 2: %d\n", status2);
    
    // writeRegister8(_i2caddr, MAX86174_MEAS2_SEL,  (0<<2) + 1); // AMB = 0, DRVa = 0
    // writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_1, (0x1 << 6) + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    // writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    // writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // MIN Settling time, PD/LED 
    // writeRegister8(_i2caddr, MAX86174_MEAS2_LEDA_CURRENT,  100); // 25 Milliamps with range set to 1 (AND THIS TO 100)
    // writeRegister8(_i2caddr, MAX86174_MEAS2_LEDB_CURRENT, 100);


    delay(10);

    // -----------------------------------------------------------------------
    /*
    // 1. Verify MEAS1_SEL is using LED1+LED2 (LEDA+LEDB), not LED3
    auto meas1_sel_check = readRegister8(_i2caddr, MAX86174_MEAS1_SEL);
    uint8_t drva = (meas1_sel_check >> 2) & 0x03;
    uint8_t drvb = meas1_sel_check & 0x03;
  //  Serial.printf("(DRVa=%d, DRVb=%d)\n", drva, drvb);
    if (drva == 1 || drvb == 2) {
      //  Serial.println("[MAX86174] ERROR: MEAS1_SEL is trying to use LED3!");
    } else {
       // Serial.println("[MAX86174] MEAS1_SEL is using LED1+LED2 only (LED3 not selected)");
    }
    
    // Set LED3 current to 0 for all measurement channels (MEAS1, MEAS2, etc.)
    // Note: LEDA=LED1, LEDB=LED2, LEDC=LED3, LEDD=LED4
    // For MEAS1: LEDA and LEDB are already set, but we can't directly set LEDC current
    
    //  Disable LED3 compensation in INTERRUPT_ENABLE_2
    
    auto int_enable_2 = readRegister8(_i2caddr, MAX86174_INTERRUPT_ENABLE_2);
    int_enable_2 &= ~MAX86174_LED3_COMPB_EN;  // Clear LED3 compensation enable
    writeRegister8(_i2caddr, MAX86174_INTERRUPT_ENABLE_2, int_enable_2);
    auto int_enable_2_after = readRegister8(_i2caddr, MAX86174_INTERRUPT_ENABLE_2);
    
    // Check STATUS_2 (this only shows voltage, not physical presence)
    // But if LED3_COMB is set, it means the sensor thinks LED3 has power
    auto status2 = readRegister8(_i2caddr, MAX86174_STATUS_2);
    
    // Verify no other MEAS channels are enabled that might use LED3
    auto sys_cfg_2 = readRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2);
    // ----------------------------------------------------------------
    */
    // writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3, MAX86174_BM_ALC_DISABLE); // Disable Ambient light cancellation.
    
    // Send SYSTEM_SYNC to start measurements
    // This is REQUIRED to start the measurement sequence after configuration
    writeRegister8(_i2caddr, MAX86174_SYSTEM_SYNC, 0x01);
    delay(100); // Give sensor time to start measurements
    
    // Check FIFO pointers after sync
    auto readPtr_after = getReadPointer();
    auto writePtr_after = getWritePointer();
   // Serial.printf("[MAX86174] FIFO after SYNC: ReadPtr=%d, WritePtr=%d\n", readPtr_after, writePtr_after);
    
    printConfig();
    status();

}
void MAX86174::printConfig() {
    auto sys_cfg_1 = readRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_1);
    auto sys_cfg_2 = readRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2);
    auto sys_cfg_3 = readRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3);
    auto meas1_sel = readRegister8(_i2caddr, MAX86174_MEAS1_SEL);
    auto meas1_cfg1= readRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_1);
    auto meas1_cfg2= readRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_2);
    auto meas1_cfg3= readRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_3);
    auto meas1_cfg4= readRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_4);
    // auto meas1_cfg4= readRegister8(_i2caddr, MAX86174_MEAS1_SEL);
   // Serial.println("-----------------------------------");
   // Serial.printf("scfg1:0x%x\n", sys_cfg_1);
    Serial.printf("scfg2:0x%x\n", sys_cfg_2);
   // Serial.printf("scfg3:0x%x\n", sys_cfg_3);
   // Serial.printf("m1sel:0x%x\n", meas1_sel);
   // Serial.printf("m1cg1:0x%x\n", meas1_cfg1);
   // Serial.printf("m1cg2:0x%x\n", meas1_cfg2);
   // Serial.printf("m1cg3:0x%x\n", meas1_cfg3);
   // Serial.printf("m1cg4:0x%x\n", meas1_cfg4);
   // Serial.println("-----------------------------------");


    
    
}

uint8_t MAX86174::status() {
    auto status1 = readRegister8(_i2caddr, MAX86174_STATUS_1);
    auto status2 = readRegister8(_i2caddr, MAX86174_STATUS_2);

    static unsigned long lastPrintTime = 0;  // remember last print
    unsigned long now = millis();

    if (MAX_DEBUG && (now - lastPrintTime >= 1000)) {
        lastPrintTime = now;
     //   Serial.printf("Status Reg 1: 0x%x, Status Reg 2: 0x%x\n", status1, status2);
    }

    return status1;
}

uint16_t MAX86174::check() {
    byte readPointer = getReadPointer();
    byte writePointer = getWritePointer();
    
    // Check for stuck FIFO condition
    auto status1_check = readRegister8(_i2caddr, MAX86174_STATUS_1);
    
    // If EXP_OVF (exposure overflow) is set, it can prevent FIFO from working
    // This happens when integration time is too long for the frame rate
    if (status1_check & MAX86174_BM_EXP_OVF) {
        static uint32_t lastOverflowClear = 0;
        if (millis() - lastOverflowClear > 5000) {
          //  Serial.println("[MAX86174::check] EXP_OVF detected - clearing overflow...");
            // Clear by reading status (read-to-clear) and flushing FIFO
            readRegister8(_i2caddr, MAX86174_STATUS_1);
            writeRegister8(_i2caddr, MAX86174_FIFO_CONFIG_2, MAX86174_BM_FIFO_FLUSH);
            delay(10);
            lastOverflowClear = millis();
        }
    }
    
    // If A_FULL is set but write pointer is 0, FIFO is stuck
    if ((status1_check & MAX86174_BM_A_FULL) && writePointer == 0 && readPointer == 0) {
        static uint32_t lastStuckClear = 0;
        if (millis() - lastStuckClear > 2000) {
            Serial.println("[MAX86174::check] FIFO stuck: A_FULL but pointers=0. Resetting...");
            writeRegister8(_i2caddr, MAX86174_FIFO_CONFIG_2, MAX86174_BM_FIFO_FLUSH | MAX86174_BM_FIFO_STAT_CLEAR);
            delay(10);
            readRegister8(_i2caddr, MAX86174_STATUS_1);
            lastStuckClear = millis();
        }
    }
    
    status();
    // Serial.println("CHECK");
    // Serial.printf("%d, %d, Pointers! Yay!\n", readPointer, writePointer);

    int numberOfSamples = 0;

    //Do we have new data?
  if (readPointer != writePointer)
  {
    //Calculate the number of readings we need to get from sensor
    numberOfSamples = writePointer - readPointer;
    if (numberOfSamples < 0) numberOfSamples += 256; //Wrap condition

    //We now have the number of readings, now calc bytes to read
    //For this example we are just doing Red and IR (3 bytes each)
    int bytesLeftToRead = numberOfSamples * num_active_channels * 3;

    //Get ready to read a burst of data from the FIFO register
    _i2cPort->beginTransmission(_i2caddr);
    _i2cPort->write(MAX86174_FIFO_DATA);
    _i2cPort->endTransmission();

    //We may need to read as many as 288 bytes so we read in blocks no larger than I2C_BUFFER_LENGTH
    //I2C_BUFFER_LENGTH changes based on the platform. 64 bytes for SAMD21, 32 bytes for Uno.
    //Wire.requestFrom() is limited to BUFFER_LENGTH which is 32 on the Uno
    while (bytesLeftToRead > 0)
    {
      int toGet = bytesLeftToRead;
      if (toGet > I2C_BUFFER_LENGTH)
      {
        //If toGet is 32 this is bad because we read 6 bytes (Red+IR * 3 = 6) at a time
        //32 % 6 = 2 left over. We don't want to request 32 bytes, we want to request 30.
        //32 % 9 (Red+IR+GREEN) = 5 left over. We want to request 27.

        toGet = I2C_BUFFER_LENGTH - (I2C_BUFFER_LENGTH % (num_active_channels * 3)); //Trim toGet to be a multiple of the samples we need to read
      }

      bytesLeftToRead -= toGet;

      //Request toGet number of bytes from sensor
      _i2cPort->requestFrom((uint8_t)_i2caddr, (uint8_t)toGet);

      while (toGet > 0)
      {
        // sense.head++; //Advance the head of the storage struct
        // sense.head %= STORAGE_SIZE; //Wrap condition

        byte temp[sizeof(int32_t)]; //Array of 4 bytes that we will convert into long
        int32_t tempLong;
        uint8_t tempTag;

        //Burst read three bytes - RED
        temp[3] = 0;
        temp[2] = _i2cPort->read();
        temp[1] = _i2cPort->read();
        temp[0] = _i2cPort->read();

        //Convert array to long
        memcpy(&tempLong, temp, sizeof(tempLong));
        // Extract Tag
        tempTag = temp[2] & 0xF0;

        tempLong &= 0x000FFFFF; //Zero out all but 20 bits // Future elijah needs to not discard the tag
        if ((tempLong & 0x00080000) != 0) tempLong |= 0xFFF00000;


        ppg_sample current_sample;
        current_sample.val = tempLong;
        current_sample.tag = tempTag;

        if (tempTag != MAX86174_TAG_MARK_INVALID)
        samples.push_back(current_sample);

        // if (activeDevices > 1)
        // {
        //   //Burst read three more bytes - IR
        //   temp[3] = 0;
        //   temp[2] = _i2cPort->read();
        //   temp[1] = _i2cPort->read();
        //   temp[0] = _i2cPort->read();

        //   //Convert array to long
        //   memcpy(&tempLong, temp, sizeof(tempLong));
		// 			//Serial.println(tempLong);
		// 		  tempLong &= 0x7FFFF; //Zero out all but 18 bits

		// 		  sense.IR[sense.head] = tempLong;
        // }

        // if (activeDevices > 2)
        // {
        //   //Burst read three more bytes - ECG
		// 			int32_t tempLongSigned;

        //   temp[3] = 0;
        //   temp[2] = _i2cPort->read();
        //   temp[1] = _i2cPort->read();
        //   temp[0] = _i2cPort->read();
		// 			//Serial.println(tempLong);
        //   //Convert array to long
        //   memcpy(&tempLongSigned, temp, sizeof(tempLongSigned));

		//   		//tempLong &= 0x3FFFF; //Zero out all but 18 bits

        //   sense.ecg[sense.head] = tempLongSigned;
        // }

        toGet -= num_active_channels * 3;
      }
    } //End while (bytesLeftToRead > 0)
  } //End readPtr != writePtr
  return (numberOfSamples); //Let the world know how much new data we found
}

boolean MAX86174::checkValidConfig() {
    auto status = readRegister8(_i2caddr, MAX86174_STATUS_2);
    if (MAX_DEBUG) Serial.printf("Status Reg 2: %x\n", status);
    if ((status & MAX86174_BM_INVALID_CFG) != 0) {
        return false;
    } else return true;
}

void MAX86174::readSamples() {
    auto b1 = readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR);
    auto b2 = readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR);
    auto b3 = readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR);

    int32_t val = ((b1 << 16 ) + (b2 << 8) + b3) & (0x000FFFFF) ;
    // sample[0] = val;
}

byte MAX86174::getReadPointer() {
    uint8_t ReadPtr = readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR);
   // Serial.printf("ReadPtr = 0x%x\n", ReadPtr);
    return (readRegister8(_i2caddr, MAX86174_FIFO_READ_PTR));
}
byte MAX86174::getWritePointer() {
    uint8_t WritePtr = readRegister8(_i2caddr, MAX86174_FIFO_WRITE_PTR);
   // Serial.printf("WritePtr= 0x%x\n", WritePtr);
    return (readRegister8(_i2caddr, MAX86174_FIFO_WRITE_PTR));
}


uint8_t MAX86174::readRegister8(uint8_t address, uint8_t reg)
{

    uint8_t tempData = 0;
    _i2cPort->beginTransmission(address);
    _i2cPort->write(reg);
    _i2cPort->endTransmission(false);

    _i2cPort->requestFrom((uint8_t)address, (uint8_t)1); // Request 1 byte
    if (_i2cPort->available())
    {

        return (_i2cPort->read());
    }
    return (0); // Fail
}

void MAX86174::writeRegister8(uint8_t address, uint8_t reg, uint8_t value)
{
   // Serial.printf("Writing 0x%x to reg 0x%x\n", value, reg); // <-- debug
    _i2cPort->beginTransmission(address);
    _i2cPort->write(reg);
    _i2cPort->write(value);
    uint8_t result = _i2cPort->endTransmission();
    if (result != 0) Serial.printf("I2C Error: %d\n", result);
}
// ----------------------------------------------------------------------------------------
// Public helper methods for LED control
uint8_t MAX86174::readReg(uint8_t reg) {
    return readRegister8(_i2caddr, reg);
}

void MAX86174::writeReg(uint8_t reg, uint8_t value) {
    writeRegister8(_i2caddr, reg, value);
}

void MAX86174::setLEDCurrent(uint8_t measChannel, uint8_t ledCurrent) {
    uint8_t ledaReg, ledbReg;
    
    // Map measurement channel to LED current register addresses
    switch(measChannel) {
        case 1:
            ledaReg = MAX86174_MEAS1_LEDA_CURRENT;
            ledbReg = MAX86174_MEAS1_LEDB_CURRENT;
            break;
        case 2:
            ledaReg = MAX86174_MEAS2_LEDA_CURRENT;
            ledbReg = MAX86174_MEAS2_LEDB_CURRENT;
            break;
        case 3:
            ledaReg = MAX86174_MEAS3_LEDA_CURRENT;
            ledbReg = MAX86174_MEAS3_LEDB_CURRENT;
            break;
        case 4:
            ledaReg = MAX86174_MEAS4_LEDA_CURRENT;
            ledbReg = MAX86174_MEAS4_LEDB_CURRENT;
            break;
        case 5:
            ledaReg = MAX86174_MEAS5_LEDA_CURRENT;
            ledbReg = MAX86174_MEAS5_LEDB_CURRENT;
            break;
        case 6:
            ledaReg = MAX86174_MEAS6_LEDA_CURRENT;
            ledbReg = MAX86174_MEAS6_LEDB_CURRENT;
            break;
        default:
            return; // Invalid channel
    }
    
    writeRegister8(_i2caddr, ledaReg, ledCurrent);
    writeRegister8(_i2caddr, ledbReg, 0); // Set LEDB to 0 (not used for single LED)
}

void MAX86174::configureLEDSelection(uint8_t measChannel, uint8_t drva, uint8_t drvb) {
    uint8_t measSelReg;
    
    // Map measurement channel to MEAS_SEL register
    switch(measChannel) {
        case 1:
            measSelReg = MAX86174_MEAS1_SEL;
            break;
        case 2:
            measSelReg = MAX86174_MEAS2_SEL;
            break;
        case 3:
            measSelReg = MAX86174_MEAS3_SEL;
            break;
        case 4:
            measSelReg = MAX86174_MEAS4_SEL;
            break;
        case 5:
            measSelReg = MAX86174_MEAS5_SEL;
            break;
        case 6:
            measSelReg = MAX86174_MEAS6_SEL;
            break;
        default:
            return; // Invalid channel
    }
    
    // MEAS_SEL format: bits [3:2] = DRVa, bits [1:0] = DRVb
    // DRVa=0: LED1, DRVa=1: LED2, DRVa=2: LED3, DRVa=3: LED4
    uint8_t value = ((drva & 0x03) << 2) | (drvb & 0x03);
    writeRegister8(_i2caddr, measSelReg, value);
}
// ----------------------------------------------------------------------------------------

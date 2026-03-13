#include "MAX86174A.h"

#define SETUP 2

bool MAX86174::begin(TwoWire &wirePort, uint32_t i2cSpeed)
{
    pinMode(i2c_en_pin, OUTPUT);
    digitalWrite(i2c_en_pin, HIGH);

    pinMode(afesel_pin, OUTPUT);
    digitalWrite(afesel_pin, LOW); // Allows user to choose address of the heckin thingamadoodle

    _i2cPort = &Wire; // Grab which port the user wants us to use

    // Don't initialize hardware here, already did it in main.cpp
    // _i2cPort->begin();
    // _i2cPort->setClock(i2cSpeed);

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

uint8_t MAX86174::readReg(uint8_t reg){
    // Wrapper function for public access
    return readRegister8(_i2caddr, reg);
}

MAX86174::MAX86174(uint8_t i2cen, uint8_t afesel)
{
    i2c_en_pin = i2cen;
    afesel_pin = afesel;
}

void MAX86174::setup()
{

    delay(10);
    writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_1, 0b00000001); // Reset Device,
    delay(20);
    writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_1, 0b00000100); // Removing PPG1 
    writeRegister8(_i2caddr, MAX86174_OUTPUT_PIN_CONFIG, 0x01); 

    // Frame Rate Configuration - 100 Hz
    writeRegister8(_i2caddr, MAX86174_FR_CLK_FRQ_SEL, 0x00);
    writeRegister8(_i2caddr, MAX86174_FR_CLK_DIVIDE_MSB, 0x01);
    writeRegister8(_i2caddr, MAX86174_FR_CLK_DIVIDE_LSB, 0x47);

    writeRegister8(_i2caddr, MAX86174_FIFO_CONFIG_2, MAX86174_BM_FIFO_FLUSH);

    // CONFIG SETUP 
     /*
     Map: 
     On noBS flex board 1,
     LED1 => LED4_DRV
     LED2 => LED2_DRV
     LED3 => LED3_DRV
     LED5 => LED1_DRV
     
     
     Flex board 2,
     670nm => LED4_DRV <- SHORTED
     770nm => LED4_DRV <- TO THIS
     810nm => LED3_DRV
     850nm => LED2_DRV
     950nm => LED1_DRV  
     PD6 => PD1_IN2 -> SFH_2706: 950nm
     PD2 => PD2_IN2 -> VEMD8080: 670/770nm, 810nm, 850nm

     */
     // THIS WORKS VVVVVVVVVVVVVVVVVVVVVVVVVVV

    // 950 nm -> on PD6 (PD1, so PPG1 with config): LED1_DRV, GET MEAS1_PPG2
    writeRegister8(_i2caddr, MAX86174_MEAS1_SEL,  LED1_DRV); // AMB = 0, DRVa = 0
    writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_1, 0x80 + MAX86174_BM_MEAS_TINT + 2); // PD2, max integration time, avg 4
    writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE) (0010 0011) -> LED_RGE = 2
    writeRegister8(_i2caddr, MAX86174_MEAS1_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // 80.1us PD settling, 24.0us LED settling time
    writeRegister8(_i2caddr, MAX86174_MEAS1_LEDA_CURRENT,  100); // 37.5 mA

    // 810 nm -> on PD2 (PD2, so PPG2 with config): LED2_DRV, GET MEAS2_PPG2
    //#if SETUP == 2 // FOR 19 mm CONFIG WITH FLEXBOARD
    writeRegister8(_i2caddr, MAX86174_MEAS2_SEL, LED2_DRV); // AMB = 0, DRVa = 1
    //#else 
    //writeRegister8(_i2caddr, MAX86174_MEAS2_SEL, LED2_DRV); // AMB = 0, DRVa = 1
    //#endif
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_1, 0x80 + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    writeRegister8(_i2caddr, MAX86174_MEAS2_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // 80.1us PD settling, 24.0us LED settling time
    writeRegister8(_i2caddr, MAX86174_MEAS2_LEDA_CURRENT,  100);

    // 670 nm -> on PD2 (PD2, so PPG2 with config): LED3_DRV, GET MEAS6_PPG2
    writeRegister8(_i2caddr, MAX86174_MEAS6_SEL,  LED3_DRV); // AMB = 0, DRVa = 2
    writeRegister8(_i2caddr, MAX86174_MEAS6_CONFIG_1, 0x80 + MAX86174_BM_MEAS_TINT + 2); // Both Photodiodes, max integration time, avg 4
    writeRegister8(_i2caddr, MAX86174_MEAS6_CONFIG_2, (1 << 4) + (3 <<2)  +3); // Range (RGE)
    writeRegister8(_i2caddr, MAX86174_MEAS6_CONFIG_3, MAX86174_BM_MEAS_PD_SETLNG + MAX86174_BM_MEAS_LED_SETLNG); // 80.1us PD settling, 24.0us LED settling time
    writeRegister8(_i2caddr, MAX86174_MEAS6_LEDA_CURRENT,  100);



    writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_2, MAX86174_BM_MEAS1_EN + MAX86174_BM_MEAS2_EN + MAX86174_BM_MEAS6_EN); // Enable MEAS1, MEAS2, MEAS6
   

    delay(10);

    // Configure interrupt pin INTB upon frame ready
    writeRegister8(_i2caddr, MAX86174_INTERRUPT_ENABLE_1, 0b01000000); // Enable frame ready interrupt (also enable HILO interrupt)
    writeRegister8(_i2caddr, MAX86174_PIN_FUNC_CONFIG, 0x06); // Falling edge of TRIG pin (default), INTB self clearing after 244us

    /* Configuring proximity pin for power consumption and detection */
    // 1.) Set PROX_AUTO[2](0x13) to 1 (MEAS6 is reserved for proximity function, dont need to enable)
    // 2.) Set THRESHOLD1_LOWER[7:0](0x53) to threshold value
    // 3.) To get Interrupt assertion for PROX -> normal mode, set THRESH2_HILO_EN[2](0x58) bit to 1
    //     set THRESHOLD2_UPPER[7:0](0x54) should be programmed to equal to THRESHOLD1_LOWER, and THRESHOLD2_LOWER[7:0](0x55) to 0
    // 4.) THRESH2_MEAS_SEL[6:4](0x50) should be programmed to select MEAS6.
    // 5.) THRESH2_PPG_SEL[7](0x51) should be programmed the same as THRESH1_PPG_SEL[6](0x51).
    // MIGHT NEED TO TWEAK TIME_HYST IF WE GET A LOT OF FALSE TRIGGERS
    writeRegister8(_i2caddr, MAX86174_SYSTEM_CONFIG_3, MAX86174_BM_PROX_AUTO + MAX86174_BM_PROX_DATA_EN); // Set PROX_AUTO and PROX_DATA bit to 1
    writeRegister8(_i2caddr, MAX86174_PPG_LO_THRESHOLD1, 0x18); // Try 50000 threshold
    // Already enabled interrupt assertion in the frame ready configuration
    writeRegister8(_i2caddr, MAX86174_PPG_HI_THRESHOLD2, 0x18); // Set equal to PPG LO THRESHOLD1
    writeRegister8(_i2caddr, MAX86174_PPG_LO_THRESHOLD2, 0);
    writeRegister8(_i2caddr, MAX86174_THRESHOLD_MEAS_SEL, 0x60); // Enable MEAS6
    writeRegister8(_i2caddr, MAX86174_THRESHOLD_HYST, 0xC0);




    // Send SYSTEM_SYNC to start measurements
    // This is REQUIRED to start the measurement sequence after configuration
    writeRegister8(_i2caddr, MAX86174_SYSTEM_SYNC, 0x01);
    delay(100); // Give sensor time to start measurements
    
    // Check FIFO pointers after sync
    auto readPtr_after = getReadPointer();
    auto writePtr_after = getWritePointer();
    //Serial.printf("[MAX86174] FIFO after SYNC: ReadPtr=%d, WritePtr=%d\n", readPtr_after, writePtr_after);
    uint8_t status2 = readRegister8(_i2caddr, MAX86174_STATUS_2);
    if(status2 & 0x80){
        Serial.printf("Invalid config, frame rate too high for configuration");
    }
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
    //  auto meas1_cfg4= readRegister8(_i2caddr, MAX86174_MEAS1_SEL);
    Serial.println("-----------------------------------");
    Serial.printf("0x11 - SYS_CONFIG1:0x%x\n", sys_cfg_1);
    Serial.printf("0x12 - SYS_CONFIG2:0x%x\n", sys_cfg_2);
    Serial.printf("0x13 - SYS_CONFIG3:0x%x\n", sys_cfg_3);
    Serial.printf("0x20 - MEAS1SEL:0x%x\n", meas1_sel);
    Serial.printf("0x21 - MEAS1_CONFIG1:0x%x\n", meas1_cfg1);
    Serial.printf("0x22 - MEAS1_CONFIG2:0x%x\n", meas1_cfg2);
    Serial.printf("0x23 - MEAS1_CONFIG3:0x%x\n", meas1_cfg3);
    Serial.printf("0x24 - MEAS1_CONFIG4:0x%x\n", meas1_cfg4);
    Serial.println("-----------------------------------");


    
    
}

uint8_t MAX86174::status() {
    auto status1 = readRegister8(_i2caddr, MAX86174_STATUS_1);
    auto status2 = readRegister8(_i2caddr, MAX86174_STATUS_2);

    static unsigned long lastPrintTime = 0;  // remember last print
    unsigned long now = millis();

    if (MAX_DEBUG && (now - lastPrintTime >= 1000)) {
        lastPrintTime = now;
        Serial.printf("Status Reg 1: %02X, Status Reg 2: %02X\n", status1, status2);
    }

    return status1;
}

void MAX86174::get_frame(){
    byte readPointer = getReadPointer();
    byte writePointer = getWritePointer();
    Serial.printf("Number of samples from MAX86174A: %d\n", writePointer-readPointer);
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
            auto status1_FIFO = readRegister8(_i2caddr, MAX86174_STATUS_1);
            Serial.printf("Status after FIFO reset: 0x%X\n", status1_FIFO);
            lastStuckClear = millis();
            //Serial.println(lastStuckClear);
        }
    }
    
    //status(); /// 1000_0001
  //   Serial.println("CHECK");
   //  Serial.printf("%d, %d, Pointers! Yay!\n", readPointer, writePointer);

    int numberOfSamples = 0;

    //Do we have new data?
  if (readPointer != writePointer)
  {
    //Calculate the number of readings we need to get from sensor
    numberOfSamples = writePointer - readPointer;
    if (numberOfSamples < 0) numberOfSamples += 256; //Wrap condition

    //We now have the number of readings, now calc bytes to read
    int bytesLeftToRead = numberOfSamples;

    // Always read in groups of 3 bytes
    uint8_t fifo_test[3];
    
    //Get ready to read a burst of data from the FIFO register
    _i2cPort->beginTransmission(_i2caddr);
    _i2cPort->write(MAX86174_FIFO_DATA);
    _i2cPort->endTransmission();

    //Wire.requestFrom() is limited to BUFFER_LENGTH which is 32 on the Uno
    //Serial.printf("bytesLeftToRead: %d\n", bytesLeftToRead);
    while (bytesLeftToRead > 0)
    {
      int toGet = bytesLeftToRead;
      if (toGet > I2C_BUFFER_LENGTH){
        toGet = I2C_BUFFER_LENGTH - (I2C_BUFFER_LENGTH % (num_active_channels * 3)); //Trim toGet to be a multiple of the samples we need to read
      }

      bytesLeftToRead -= toGet;

      //Request toGet number of bytes from sensor
      _i2cPort->requestFrom((uint8_t)_i2caddr, (uint8_t)toGet);

      while (toGet > 0)
      {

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
        //Serial.printf("TEMP LONG: 0x%08X\n", tempLong);
        tempTag = temp[2] & 0xF0;

        tempLong &= 0x000FFFFF; //Zero out all but 20 bits // Future elijah needs to not discard the tag
        if ((tempLong & 0x00080000) != 0) tempLong |= 0xFFF00000;

        ppg_sample current_sample;
        current_sample.val = tempLong;
        current_sample.tag = tempTag;


        if (tempTag != MAX86174_TAG_MARK_INVALID){
            samples.push_back(current_sample);
        } else {
            //Serial.printf("TAG MARK INVALID");
        }
        

        toGet -= 3;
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

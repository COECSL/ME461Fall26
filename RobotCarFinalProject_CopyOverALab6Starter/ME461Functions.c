// Included Files
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include "F28x_Project.h"
#include "driverlib.h"
#include "device.h"
#include "F28379dSerial.h"
#include "LEDPatterns.h"
#include "dsp.h"
#include "fpu32/fpu_rfft.h"
#include "xy.h"
#include "F28379dCAN.h"

int16_t EPwm1A_F28027 = 1500;
int16_t EPwm1B_F28027 = 1500;
int16_t CurrentChip = 1; //MPU9250
int16_t DAN28027Garbage = 0;
int16_t dan28027adc1 = 0;
int16_t dan28027adc2 = 0;

#define PI 3.1415926535897932384626433832795

void SetME461Gpios(void) {
        // Blue LED on LaunchPad
    GPIO_SetupPinMux(31, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(31, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO31 = 1;

    // Red LED on LaunchPad
    GPIO_SetupPinMux(34, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(34, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBSET.bit.GPIO34 = 1;

    // LED1 and PWM Pin
    GPIO_SetupPinMux(22, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(22, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO22 = 1;

    // LED2
    GPIO_SetupPinMux(94, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(94, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCCLEAR.bit.GPIO94 = 1;

    // LED3
    GPIO_SetupPinMux(95, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(95, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCCLEAR.bit.GPIO95 = 1;

    // LED4
    GPIO_SetupPinMux(97, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(97, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDCLEAR.bit.GPIO97 = 1;

    // LED5
    GPIO_SetupPinMux(111, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(111, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDCLEAR.bit.GPIO111 = 1;

    // LED6
    GPIO_SetupPinMux(130, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(130, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO130 = 1;

    // LED7
    GPIO_SetupPinMux(131, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(131, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO131 = 1;

    // LED8
    GPIO_SetupPinMux(25, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(25, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO25 = 1;

    // LED9
    GPIO_SetupPinMux(26, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(26, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO26 = 1;

    // LED10
    GPIO_SetupPinMux(27, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(27, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO27 = 1;

    // LED11
    GPIO_SetupPinMux(60, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(60, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBCLEAR.bit.GPIO60 = 1;

    // LED12
    GPIO_SetupPinMux(61, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(61, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBCLEAR.bit.GPIO61 = 1;

    // LED13
    GPIO_SetupPinMux(157, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(157, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO157 = 1;

    // LED14
    GPIO_SetupPinMux(158, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(158, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO158 = 1;

    // LED15
    GPIO_SetupPinMux(159, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(159, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO159 = 1;

    // LED16
    GPIO_SetupPinMux(160, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(160, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPFCLEAR.bit.GPIO160 = 1;

    // WIZNET Reset
    GPIO_SetupPinMux(0, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(0, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO0 = 1;

    // ESP8266 Reset
    GPIO_SetupPinMux(1, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(1, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO1 = 1;

    // SPIRAM  CS  Chip Select
    GPIO_SetupPinMux(19, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(19, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO19 = 1;

    // DRV8874 #1 DIR  Direction
    GPIO_SetupPinMux(29, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(29, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO29 = 1;

    // DRV8874 #2 DIR  Direction
    GPIO_SetupPinMux(32, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(32, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBSET.bit.GPIO32 = 1;

    GPIO_SetupPinMux(52, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(52, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBCLEAR.bit.GPIO52 = 1;

    // DAN28027  CS  Chip Select
    GPIO_SetupPinMux(9, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(9, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO9 = 1;

    // MPU9250  CS  Chip Select
    GPIO_SetupPinMux(66, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(66, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;

    // WIZNET  CS  Chip Select
    GPIO_SetupPinMux(125, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(125, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDSET.bit.GPIO125 = 1;

    // PushButton 1
    GPIO_SetupPinMux(4, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(4, GPIO_INPUT, GPIO_PULLUP);

    // PushButton 2
    GPIO_SetupPinMux(5, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(5, GPIO_INPUT, GPIO_PULLUP);

    // PushButton 3
    GPIO_SetupPinMux(6, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(6, GPIO_INPUT, GPIO_PULLUP);

    // PushButton 4
    GPIO_SetupPinMux(7, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(7, GPIO_INPUT, GPIO_PULLUP);

    // Joy Stick Pushbutton
    GPIO_SetupPinMux(8, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(8, GPIO_INPUT, GPIO_PULLUP);

}

void init_EPWM2AB(void) {
    EPwm2Regs.TBCTL.bit.CTRMODE = 0;       // Lab2: Set counter mode to count up
    EPwm2Regs.TBCTL.bit.FREE_SOFT = 2;     // Lab2: Set to free run
    EPwm2Regs.TBCTL.bit.PHSEN = 0;         // Lab2: Disable phase loading
    EPwm2Regs.TBCTL.bit.CLKDIV = 0;        // Lab2: Set clock div to 1
    EPwm2Regs.TBCTR = 0;                   // Lab 2: Clear CTR reg
    EPwm2Regs.TBPRD = 2500;                // Lab 2: set carrier freq to to 20 khz (50 * 10^6 / (20 * 10^3))
    EPwm2Regs.CMPA.bit.CMPA = 1250;        // Lab 2: Set duty cycle to 0
    EPwm2Regs.AQCTLA.bit.CAU = 1;          // Lab 2: Clear output once ctr reaches compare
    EPwm2Regs.AQCTLA.bit.ZRO = 2;          // Lab 2: Set output high once ctr reaches compare
    EPwm2Regs.AQCTLB.bit.CBU = 1;          // Lab 2: Clear output once ctr reaches compare
    EPwm2Regs.AQCTLB.bit.ZRO = 2;          // Lab 2: Set output high once ctr reaches compare
    EPwm2Regs.CMPB.bit.CMPB = 1250;        // Lab 2: Set duty cycle to 0
    EPwm2Regs.TBPHS.bit.TBPHS = 0;         // Lab 2: just in case
    GPIO_SetupPinMux(2, GPIO_MUX_CPU1, 1); // Lab 2: Setup GPIO2 to EPWM2A (select 1)
    GPIO_SetupPinMux(3, GPIO_MUX_CPU1, 1); // Lab 2: Setup GPIO3 to EPWM2B (select 1)
    EALLOW;                             // Below are protected registers
    GpioCtrlRegs.GPAPUD.bit.GPIO2 = 1;  // For EPWM2A
    GpioCtrlRegs.GPAPUD.bit.GPIO3 = 1;  // For EPWM2B
    EDIS;
}

void init_EPWM8AB_RCServo(void){ 
    // EPWM8A, EPWM8B
    EPwm8Regs.TBCTL.bit.CTRMODE = 0;
    EPwm8Regs.TBCTL.bit.FREE_SOFT = 2;
    EPwm8Regs.TBCTL.bit.PHSEN = 0;
    EPwm8Regs.TBCTL.bit.CLKDIV = 4;
    EPwm8Regs.TBCTR = 0;
    EPwm8Regs.TBPRD = 62500;
    EPwm8Regs.CMPA.bit.CMPA = 5000;
    EPwm8Regs.CMPB.bit.CMPB = 5000;
    EPwm8Regs.AQCTLA.bit.CAU = 1;
    EPwm8Regs.AQCTLB.bit.CBU = 1;
    EPwm8Regs.AQCTLA.bit.ZRO = 2;
    EPwm8Regs.AQCTLB.bit.ZRO = 2;
    EPwm8Regs.TBPHS.bit.TBPHS = 0;
    GPIO_SetupPinMux(14, GPIO_MUX_CPU1, 1);
    GPIO_SetupPinMux(15, GPIO_MUX_CPU1, 1);
    EALLOW;                             // Below are protected registers
    GpioCtrlRegs.GPAPUD.bit.GPIO14 = 1; // For EPWM8A
    GpioCtrlRegs.GPAPUD.bit.GPIO15 = 1; // For EPWM8B
    EDIS;
}


void init_EPWM9A_Song(void){
    // EPWM9A
    EPwm9Regs.TBCTL.bit.CTRMODE = 0;
    EPwm9Regs.TBCTL.bit.FREE_SOFT = 2;
    EPwm9Regs.TBCTL.bit.PHSEN = 0;
    EPwm9Regs.TBCTL.bit.CLKDIV = 1;
    EPwm9Regs.TBCTR = 0;
    EPwm9Regs.TBPRD = 0;
    EPwm9Regs.AQCTLA.bit.CAU = 0;
    EPwm9Regs.AQCTLA.bit.ZRO = 3;
    EPwm9Regs.TBPHS.bit.TBPHS = 0;
    GPIO_SetupPinMux(16, GPIO_MUX_CPU1, 5);
    EALLOW;                             // Below are protected registers
    GpioCtrlRegs.GPAPUD.bit.GPIO16 = 1; // For EPWM9A
    EDIS;
}

void init_DACs(void) {
    // Enable DACA and DACB outputs
    EALLOW;
    DacaRegs.DACOUTEN.bit.DACOUTEN = 1; // enable dacA output-->uses ADCINA0
    DacaRegs.DACCTL.bit.LOADMODE = 0;   // load on next sysclk
    DacaRegs.DACCTL.bit.DACREFSEL = 1;  // use ADC VREF as reference voltage

    DacbRegs.DACOUTEN.bit.DACOUTEN = 1; // enable dacB output-->uses ADCINA1
    DacbRegs.DACCTL.bit.LOADMODE = 0;   // load on next sysclk
    DacbRegs.DACCTL.bit.DACREFSEL = 1;  // use ADC VREF as reference voltage
    EDIS;
}

// This function sets DACA to the voltage between 0V and 3V passed to this function.
// If outside 0V to 3V the output is saturated at 0V to 3V
// Example code
// float myu = 2.25;
// setDACA(myu); // DACA will now output 2.25 Volts
void setDACA(float dacouta0) {
    int16_t DACOutInt = 0;
    DACOutInt = (4096.0 / 3.0) * dacouta0; // perform scaling of 0 � almost 3V to 0 - 4095
    if (DACOutInt > 4095)
        DACOutInt = 4095;
    if (DACOutInt < 0)
        DACOutInt = 0;

    DacaRegs.DACVALS.bit.DACVALS = DACOutInt;
}

void setDACB(float dacouta1) {
    int16_t DACOutInt = 0;
    DACOutInt = (4096.0 / 3.0) * dacouta1; // perform scaling of 0 � almost 3V to 0 - 4095
    if (DACOutInt > 4095)
        DACOutInt = 4095;
    if (DACOutInt < 0)
        DACOutInt = 0;

    DacbRegs.DACVALS.bit.DACVALS = DACOutInt;
}

void init_eQEPs(void) {

    // setup eQEP1 pins for input
    EALLOW;
    // Disable internal pull-up for the selected output pins for reduced power consumption
    GpioCtrlRegs.GPAPUD.bit.GPIO20 = 1;   // Disable pull-up on GPIO20 (EQEP1A)
    GpioCtrlRegs.GPAPUD.bit.GPIO21 = 1;   // Disable pull-up on GPIO21 (EQEP1B)
    GpioCtrlRegs.GPAQSEL2.bit.GPIO20 = 2; // Qual every 6 samples
    GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 2; // Qual every 6 samples
    EDIS;
    // This specifies which of the possible GPIO pins will be EQEP1 functional pins.
    // Comment out other unwanted lines.
    GPIO_SetupPinMux(20, GPIO_MUX_CPU1, 1);
    GPIO_SetupPinMux(21, GPIO_MUX_CPU1, 1);
    EQep1Regs.QEPCTL.bit.QPEN = 0;      // make sure eqep in reset
    EQep1Regs.QDECCTL.bit.QSRC = 0;     // Quadrature count mode
    EQep1Regs.QPOSCTL.all = 0x0;        // Disable eQep Position Compare
    EQep1Regs.QCAPCTL.all = 0x0;        // Disable eQep Capture
    EQep1Regs.QEINT.all = 0x0;          // Disable all eQep interrupts
    EQep1Regs.QPOSMAX = 0xFFFFFFFF;     // use full range of the 32 bit count
    EQep1Regs.QEPCTL.bit.FREE_SOFT = 2; // EQep uneffected by emulation suspend in Code Composer
    EQep1Regs.QPOSCNT = 0;
    EQep1Regs.QEPCTL.bit.QPEN = 1; // Enable EQep

    // setup QEP2 pins for input
    EALLOW;
    // Disable internal pull-up for the selected output pinsfor reduced power consumption
    GpioCtrlRegs.GPBPUD.bit.GPIO54 = 1;   // Disable pull-up on GPIO54 (EQEP2A)
    GpioCtrlRegs.GPBPUD.bit.GPIO55 = 1;   // Disable pull-up on GPIO55 (EQEP2B)
    GpioCtrlRegs.GPBQSEL2.bit.GPIO54 = 2; // Qual every 6 samples
    GpioCtrlRegs.GPBQSEL2.bit.GPIO55 = 2; // Qual every 6 samples
    EDIS;
    GPIO_SetupPinMux(54, GPIO_MUX_CPU1, 5); // set GPIO54 and eQep2A
    GPIO_SetupPinMux(55, GPIO_MUX_CPU1, 5); // set GPIO54 and eQep2B
    EQep2Regs.QEPCTL.bit.QPEN = 0;          // make sure qep reset
    EQep2Regs.QDECCTL.bit.QSRC = 0;         // Quadrature count mode
    EQep2Regs.QPOSCTL.all = 0x0;            // Disable eQep Position Compare
    EQep2Regs.QCAPCTL.all = 0x0;            // Disable eQep Capture
    EQep2Regs.QEINT.all = 0x0;              // Disable all eQep interrupts
    EQep2Regs.QPOSMAX = 0xFFFFFFFF;         // use full range of the 32 bit count.
    EQep2Regs.QEPCTL.bit.FREE_SOFT = 2;     // EQep uneffected by emulation suspend
    EQep2Regs.QPOSCNT = 0;
    EQep2Regs.QEPCTL.bit.QPEN = 1; // Enable EQep
}

float readEncLeft(void) {
    int32_t raw = 0;
    uint32_t QEP_maxvalue = 0xFFFFFFFFU; // 4294967295U

    raw = EQep1Regs.QPOSCNT;
    if (raw >= QEP_maxvalue / 2)
        raw -= QEP_maxvalue; // I don't think this is needed and never true

    // 100 slits in the encoder disk so 100 square waves per one revolution of the
    // DC motor's back shaft.  Then Quadrature Decoder mode multiplies this by 4 so 400 counts per one rev // of the DC
    // motor's back shaft.  Then the gear motor's gear ratio is 30:1.
    return (-raw * (2 * PI / 12000.0));
}

float readEncRight(void) {

    int32_t raw = 0;
    uint32_t QEP_maxvalue = 0xFFFFFFFFU; // 4294967295U  -1 32bit signed int

    raw = EQep2Regs.QPOSCNT;
    if (raw >= QEP_maxvalue / 2)
        raw -= QEP_maxvalue; // I don't think this is needed and never true

    // 100 slits in the encoder disk so 100 square waves per one revolution of the
    // DC motor's back shaft.  Then Quadrature Decoder mode multiplies this by 4 so 400 counts per one rev // of the DC
    // motor's back shaft.  Then the gear motor's gear ratio is 30:1.
    return (raw * (2 * PI / 12000.0));
}

void setEPWM2A(float controleffort) {

    if (controleffort > 10) { // lab2: cap from -10 to positive 10
        controleffort = 10;
    } else if (controleffort < -10) { // lab2: cap from -10 to positive 10
        controleffort = -10;
    }

    EPwm2Regs.CMPA.bit.CMPA = ((controleffort + 10.0) / 20.0) *
                              EPwm2Regs.TBPRD; // Lab2: shift control effort to positive then scale it to 0-2500
}
void setEPWM2B(float controleffort) {
    if (controleffort > 10) { // lab2: cap from -10 to positive 10
        controleffort = 10;
    } else if (controleffort < -10) { // lab2: cap from -10 to positive 10
        controleffort = -10;
    }
    EPwm2Regs.CMPB.bit.CMPB = ((-controleffort + 10.0) / 20.0) *
                              EPwm2Regs.TBPRD; // Lab2: shift control effort to positive then scale it to 0-2500
}

void setF28027EPWM1A(float controleffort) {
    if (controleffort < -10) {
        controleffort = -10;
    }
    if (controleffort > 10) {
        controleffort = 10;
    }
    float value = (controleffort + 10) * 3000.0 / 20.0;
    EPwm1A_F28027 = (int16_t)value; // Set global variable that is sent over SPI to F28027
}

void setF28027EPWM1B(float controleffort) {
    if (controleffort < -10) {
        controleffort = -10;
    }
    if (controleffort > 10) {
        controleffort = 10;
    }
    float value = (-controleffort + 10) * 3000.0 / 20.0;
    EPwm1B_F28027 = (int16_t)value; // Set global variable that is sent over SPI to F28027
}

void setEPWM8A_RCServo(float angle) {
    if (angle > 90.0) {
        angle = 90.0;
    }

    if (angle < -90.0) {
        angle = -90.0;
    }
    EPwm8Regs.CMPA.bit.CMPA = (((4.0 / 90.0) * angle + 8.0) / 100.0) * (EPwm8Regs.TBPRD);
}

void setEPWM8B_RCServo(float angle) {
    if (angle > 90.0) {
        angle = 90.0;
    }

    if (angle < -90.0) {
        angle = -90.0;
    }
    EPwm8Regs.CMPB.bit.CMPB = (((4.0 / 90.0) * angle + 8.0) / 100.0) * (EPwm8Regs.TBPRD);
}

int16_t ReadPushButtons(void) {
    int16_t temp_ret = 0;
    if (GpioDataRegs.GPADAT.bit.GPIO4 == 0) {
        temp_ret = temp_ret | 0x1;
    }
    if (GpioDataRegs.GPADAT.bit.GPIO5 == 0) {
        temp_ret = temp_ret | 0x2;
    }
    if (GpioDataRegs.GPADAT.bit.GPIO6 == 0) {
        temp_ret = temp_ret | 0x4;
    }
    if (GpioDataRegs.GPADAT.bit.GPIO7 == 0) {
        temp_ret = temp_ret | 0x8;
    }
    return temp_ret;
}

void SetLEDsAsBits(uint16_t LED16bits) {
    // LED 1 - GPIO22
    if ((LED16bits & 0x1) == 0x1) {
        GpioDataRegs.GPASET.bit.GPIO22 = 1;
    }
    else {
        GpioDataRegs.GPACLEAR.bit.GPIO22 = 1;
    }
    // LED 2 - GPIO94
    if ((LED16bits & 0x2) == 0x2) {
        GpioDataRegs.GPCSET.bit.GPIO94 = 1;
    }
    else {
        GpioDataRegs.GPCCLEAR.bit.GPIO94 = 1;
    }
    //LED3 
    if ((LED16bits & 0x4) == 0x4) {
        GpioDataRegs.GPCSET.bit.GPIO95 = 1;
    }
    else {
        GpioDataRegs.GPCCLEAR.bit.GPIO95 = 1;
    }
    //LED4
    if ((LED16bits & 0x8) == 0x8) {
        GpioDataRegs.GPDSET.bit.GPIO97 = 1;
    }
    else {
        GpioDataRegs.GPDCLEAR.bit.GPIO97 = 1;
    }
    //LED5
    if ((LED16bits & 0x10) == 0x10) {
        GpioDataRegs.GPDSET.bit.GPIO111 = 1;
    }
    else {
        GpioDataRegs.GPDCLEAR.bit.GPIO111 = 1;
    }
    //LED6
    if ((LED16bits & 0x20) == 0x20) {
        GpioDataRegs.GPESET.bit.GPIO130 = 1;
    }
    else {
        GpioDataRegs.GPECLEAR.bit.GPIO130 = 1;
    }
    //LED7
    if ((LED16bits & 0x40) == 0x40) {
        GpioDataRegs.GPESET.bit.GPIO131 = 1;
    }
    else {
        GpioDataRegs.GPECLEAR.bit.GPIO131 = 1;
    }
    //LED8
    if ((LED16bits & 0x80) == 0x80) {
        GpioDataRegs.GPASET.bit.GPIO25 = 1;
    }
    else {
        GpioDataRegs.GPACLEAR.bit.GPIO25 = 1;
    }
    //LED9
    if ((LED16bits & 0x100) == 0x100) {
        GpioDataRegs.GPASET.bit.GPIO26 = 1;
    }
    else {
        GpioDataRegs.GPACLEAR.bit.GPIO26 = 1;
    }
    //LED10
    if ((LED16bits & 0x200) == 0x200) {
        GpioDataRegs.GPASET.bit.GPIO27 = 1;
    }
    else {
        GpioDataRegs.GPACLEAR.bit.GPIO27 = 1;
    }
    //LED11
    if ((LED16bits & 0x400) == 0x400) {
        GpioDataRegs.GPBSET.bit.GPIO60 = 1;
    }
    else {
        GpioDataRegs.GPBCLEAR.bit.GPIO60 = 1;
    }
    //LED12
    if ((LED16bits & 0x800) == 0x800) {
        GpioDataRegs.GPBSET.bit.GPIO61 = 1;
    }
    else {
        GpioDataRegs.GPBCLEAR.bit.GPIO61 = 1;
    }
    //LED13
    if ((LED16bits & 0x1000) == 0x1000) {
        GpioDataRegs.GPESET.bit.GPIO157 = 1;
    }
    else {
        GpioDataRegs.GPECLEAR.bit.GPIO157 = 1;
    }
    //LED14
    if ((LED16bits & 0x2000) == 0x2000) {
        GpioDataRegs.GPESET.bit.GPIO158 = 1;
    }
    else {
        GpioDataRegs.GPECLEAR.bit.GPIO158 = 1;
    }
    //LED15
    if ((LED16bits & 0x4000) == 0x4000) {
        GpioDataRegs.GPESET.bit.GPIO159 = 1;
    }
    else {
        GpioDataRegs.GPECLEAR.bit.GPIO159 = 1;
    }
    //LED16
    if ((LED16bits & 0x8000) == 0x8000) {
        GpioDataRegs.GPFSET.bit.GPIO160 = 1;
    }
    else {
        GpioDataRegs.GPFCLEAR.bit.GPIO160 = 1;
    }
}

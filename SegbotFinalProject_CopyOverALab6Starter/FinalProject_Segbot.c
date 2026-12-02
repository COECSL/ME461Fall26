// #############################################################################
//  FILE:   LAB6starter_main.c
//
//  TITLE:  Lab6 Starter
// #############################################################################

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
#include "song.h"
#include "dsp.h"
#include "fpu32/fpu_rfft.h"
#include "xy.h"
#include "F28379dCAN.h"
#include "ME461Functions.h"

#define PI 3.1415926535897932384626433832795
#define TWOPI 6.283185307179586476925286766559
#define HALFPI 1.5707963267948966192313216916398
// The Launchpad's CPU Frequency set to 200 you should not change this value
#define LAUNCHPAD_CPU_FREQUENCY 200

// Interrupt Service Routines predefinition
__interrupt void cpu_timer0_isr(void);
__interrupt void cpu_timer1_isr(void);
__interrupt void cpu_timer2_isr(void);
__interrupt void SWI_isr(void);
__interrupt void SPIB_isr(void);
__interrupt void ADCA_ISR (void);
__interrupt void ADCD_ISR (void);

int16_t adcd0result = 0;
int16_t adcd1result = 0;
float adcd0volts = 0;
float adcd1volts = 0;
int32_t numADCDcalls = 0;

void setupSpib(void);

int32_t song_index = 0;

extern uint32_t dis_1;
extern uint32_t dis_3;
extern uint32_t measure_status_1;
extern uint32_t measure_status_3;

// Count variables
uint32_t numTimer0calls = 0;
uint32_t numTimer1calls = 0;
uint32_t numTimer2calls = 0;
uint32_t numSWIcalls = 0;
int32_t numADCAcalls = 0;

extern uint32_t numRXA;
extern uint32_t numRXB;
extern uint32_t numRXC;
extern uint32_t numRXD;

uint16_t UARTPrint = 0;

uint16_t LEDdisplaynum = 0;

int16_t adca0result = 0;
int16_t adca1result = 0;
float joy0 = 0;
float joy1 = 0;

int16_t accelx_raw = 0;
int16_t accely_raw = 0;
int16_t accelz_raw = 0;
int16_t gyrox_raw = 0;
int16_t gyroy_raw = 0;
int16_t gyroz_raw = 0;
float accelx = 0;
float accely = 0;
float accelz = 0;
float gyrox = 0;
float gyroy = 0;
float gyroz = 0;
float accelx_offset = 0;
float accely_offset = 0;
float accelz_offset = 0;
float gyrox_offset = 0;
float gyroy_offset = 0;
float gyroz_offset = 0;
float accelzBalancePoint = -.76; // for segbot
uint16_t temp = 0;
int16_t doneCal = 0;
float tilt_value = 0;
float tilt_array[4] = {0, 0, 0, 0};
float gyro_value = 0;
float gyro_array[4] = {0, 0, 0, 0};
float LeftWheel = 0;
float RightWheel = 0;
float LeftWheelArray[4] = {0, 0, 0, 0};
float RightWheelArray[4] = {0, 0, 0, 0};
// Kalman Filter vars
float T = 0.001; // sample rate, 1ms
float Q = 0.01;  // made global to enable changing in runtime
float R = 25000; // 50000;
float kalman_tilt = 0;
float kalman_P = 22.365;
int16_t numSPIBcalls = -1;
float pred_P = 0;
float kalman_K = 0;
int32_t LEDBlinkCount = 0;
int16_t calibration_state = 0;
int32_t calibration_count = 0;
float uLeft = 0;
float uRight = 0;

float RightDistance = 0;
float FrontDistance = 0;

float VLeftK = 0;
float LeftWheel_1 = 0;
float VRightK = 0;
float RightWheel_1 = 0;

float KpWallFollow = .006;
float RightDesired = 200.0;
uint16_t right_wall_follow_state = 0;
float KpFrontwall = 0.002;
float RightWallFollow_VelRight = 6.0;
float RightWallFollow_Threshold1 = 300.0;
float RightWallFollow_Threshold2 = 700.0;
float RightWallFollow_VelFront = 3.0;

float LeftVelFilt = 0;
float LeftVelFilt_1 = 0;
float RightVelFilt = 0;
float RightVelFilt_1 = 0;
float gyrorate_dot = 0;
float gyrorate_dot_1 = 0;
float gyro_value_1 = 0;
float K1 = -60;
float K2 = -4.5;
float K3 = -1.1;
float K4 = -0.1;
float ubal = 0;

float WhlDiff = 0;
float WhlDiff_1 = 0;
float errorDiff = 0;
float errorDiff_1 = 0;
float turnrate = 0;
float turnrate_1 = 0;
float intDiff = 0;
float intDiff_1 = 0;
float vel_WhlDiff = 0;
float vel_WhlDiff_1 = 0;
float KpDiff = 3.0;
float KiDiff = 0.0;//20.0;
float KdDiff = 0.08;
float turnref = 0;
float turnref_1 = 0;
float turn_Ceffort = 0;

float ForwardBackwardCommand = 0;
float eSpeed = 0;
float eSpeed_1 = 0;
float Segbot_refSpeed = 0;
float IK_eSpeed = 0;
float IK_eSpeed_1 = 0;
float KpSpeed = 0.35;
float KiSpeed = 1.5;

float Rwh = (0.119 / 2); // meters
float Wr = 0.173; // meters
float PhiR = 0;
float dotThetaAvg = 0;
float dotxRk = 0;
float dotyRk = 0;
float xRk = 0;
float yRk = 0;
float dotxRk_1 = 0;
float dotyRk_1 = 0;
float xRk_1 = 0;
float yRk_1 = 0;

float printPY1 = 0;
float printPY2 = 0;
float printPY3 = 0;
float printPY4 = 0;
float printPY5 = 0;
float printPY6 = 0;
float printPY7 = 0;
float printPY8 = 0;

extern uint16_t NewPYData;
extern float fromPYvalues[PYNUM_TOFROM_FLOATS];
extern PYSendFloats_t DataToPython;
extern char PYsenddata[PYNUM_TOFROM_FLOATS * 4 + 2];
extern uint16_t newLinuxCommands;
extern float LinuxCommands[CMDNUM_FROM_FLOATS];

#define NUMWAYPOINTS 8
uint16_t statePos = 0;
pose robotdest[NUMWAYPOINTS]; // array of waypoints for the robot

float compass_angle = 0.0;
// float max_mx = 53;
// float min_mx = -92;
// float max_my = 73;
// float min_my = -86;
// float max_mz = 273;
// float min_mz = 125;

float mx_offset = (56 + -56) / 2.0; //(max_mx + min_mx)/2.0
float my_offset = (110 + -3) / 2.0; // (max_my + min_my)/2.0
float mz_offset = 0;                //(273 + 125)/2.0; // (max_mz + min_mz)/2.0

int16_t mx_raw = 0;
int16_t my_raw = 0;
int16_t mz_raw = 0;

float mx = 0;
float my = 0;
float mz = 0;

extern uint16_t NewCAMDataThreshold1;  // Flag new data
extern float fromCAMvaluesThreshold1[CAMNUM_FROM_FLOATS];
extern uint16_t NewCAMDataThreshold2;  // Flag new data
extern float fromCAMvaluesThreshold2[CAMNUM_FROM_FLOATS];
float Thres1_L[3]= {0,0,0};  //Area, Row, Column Largest
float Thres1_M[3]= {0,0,0};  //Area, Row, Column Medium
float Thres1_S[3]= {0,0,0};  //Area, Row, Column Small

float Thres2_L[3]= {0,0,0};  //Area, Row, Column Largest
float Thres2_M[3]= {0,0,0};  //Area, Row, Column Medium
float Thres2_S[3]= {0,0,0};  //Area, Row, Column Small

int16_t RobotState = 5;
int32_t checkfronttally = 0;
int32_t StateMachineDelayCount = 0;
int32_t RightWallFollowtime = 0;

uint16_t RobotStateLEDDisplayCount = 0;
int16_t pastRobotStateForLEDDisplay = 0;

// adca1 pie interrupt
__interrupt void ADCA_ISR(void) {
    adca0result = AdcaResultRegs.ADCRESULT0;
    adca1result = AdcaResultRegs.ADCRESULT1;

    // Here covert ADCIND0 to volts
    joy0 = adca0result * (3.0 / 4096.0);
    joy1 = adca1result * (3.0 / 4096.0);

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPIFFRX.bit.RXFFIL = 12;
    SpibRegs.SPITXBUF = 0xBA00;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;

    numADCAcalls++;
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; // clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

void main(void) {
    // PLL, WatchDog, enable Peripheral Clocks
    // This example function is found in the F2837xD_SysCtrl.c file.
    InitSysCtrl();

    InitGpio();

    SetME461Gpios();
    
    // Initialize the CAN controller
    InitCANB();

    // Clear all interrupts and initialize PIE vector table:
    // Disable CPU interrupts
    DINT;

    // Initialize the PIE control registers to their default state.
    // The default state is all PIE interrupts disabled and flags
    // are cleared.
    // This function is found in the F2837xD_PieCtrl.c file.
    InitPieCtrl();

    // Disable CPU interrupts and clear all CPU interrupt flags:
    IER = 0x0000;
    IFR = 0x0000;

    // Initialize the PIE vector table with pointers to the shell Interrupt
    // Service Routines (ISR).
    // This will populate the entire table, even if the interrupt
    // is not used in this example.  This is useful for debug purposes.
    // The shell ISR routines are found in F2837xD_DefaultIsr.c.
    // This function is found in F2837xD_PieVect.c.
    InitPieVectTable();

    // Interrupts that are used in this example are re-mapped to
    // ISR functions found within this project
    EALLOW; // This is needed to write to EALLOW protected registers
    PieVectTable.TIMER0_INT = &cpu_timer0_isr;
    PieVectTable.TIMER1_INT = &cpu_timer1_isr;
    PieVectTable.TIMER2_INT = &cpu_timer2_isr;
    PieVectTable.SCIA_RX_INT = &RXAINT_recv_ready;
    PieVectTable.SCIB_RX_INT = &RXBINT_recv_ready;
    PieVectTable.SCIC_RX_INT = &RXCINT_recv_ready;
    PieVectTable.SCID_RX_INT = &RXDINT_recv_ready;
    PieVectTable.SCIA_TX_INT = &TXAINT_data_sent;
    PieVectTable.SCIB_TX_INT = &TXBINT_data_sent;
    PieVectTable.SCIC_TX_INT = &TXCINT_data_sent;
    PieVectTable.SCID_TX_INT = &TXDINT_data_sent;
    PieVectTable.SPIB_RX_INT = &SPIB_isr;
    PieVectTable.EMIF_ERROR_INT = &SWI_isr;
    PieVectTable.ADCA1_INT = &ADCA_ISR;
    PieVectTable.CANB0_INT = &can_isr;
    PieVectTable.ADCD1_INT = &ADCD_ISR;

    EDIS; // This is needed to disable write to EALLOW protected registers

    // Initialize the CpuTimers Device Peripheral. This function can be
    // found in F2837xD_CpuTimers.c
    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every given period:
    // 200MHz CPU Freq,                       Period (in uSeconds)
    ConfigCpuTimer(&CpuTimer0, LAUNCHPAD_CPU_FREQUENCY, 5000);
    ConfigCpuTimer(&CpuTimer1, LAUNCHPAD_CPU_FREQUENCY, 150000);
    ConfigCpuTimer(&CpuTimer2, LAUNCHPAD_CPU_FREQUENCY, 20000);

    // Enable CpuTimer Interrupt bit TIE
    CpuTimer0Regs.TCR.all = 0x4000;
    CpuTimer1Regs.TCR.all = 0x4000;
    CpuTimer2Regs.TCR.all = 0x4000;

    init_serialSCIA(&SerialA, 115200);

    DELAY_US(10000);

    robotdest[0].x = 2 * 0.3048;
    robotdest[0].y = 1 * 0.3048;
    robotdest[1].x = 3 * 0.3048;
    robotdest[1].y = 2 * 0.3048;
    robotdest[2].x = 3 * 0.3048;
    robotdest[2].y = 4 * 0.3048;
    robotdest[3].x = 3 * 0.3048;
    robotdest[3].y = 8 * 0.3048;
    robotdest[4].x = 0 * 0.3048;
    robotdest[4].y = 8 * 0.3048;
    robotdest[5].x = -3 * 0.3048;
    robotdest[5].y = 6 * 0.3048;
    robotdest[6].x = -3 * 0.3048;
    robotdest[6].y = 3 * 0.3048;
    robotdest[7].x = 0 * 0.3048;
    robotdest[7].y = 0 * 0.3048;

    EPwm5Regs.ETSEL.bit.SOCAEN = 0;     // Disable SOC on A group
    EPwm5Regs.TBCTL.bit.CTRMODE = 3;    // freeze counter
    EPwm5Regs.ETSEL.bit.SOCASEL = 2;    // Select Event when counter equal to PRD
    EPwm5Regs.ETPS.bit.SOCAPRD = 1;     // Generate pulse on 1st event (�pulse� is the same as �trigger�)
    EPwm5Regs.TBCTR = 0x0;              // Clear counter
    EPwm5Regs.TBPHS.bit.TBPHS = 0x0000; // Phase is 0
    EPwm5Regs.TBCTL.bit.PHSEN = 0;      // Disable phase loading
    EPwm5Regs.TBCTL.bit.CLKDIV = 0;     // divide by 1 50Mhz Clock
    EPwm5Regs.TBPRD = 50000;            // Set Period to 1ms sample. Input clock is 50MHz.
    // Notice here that we are not setting CMPA or CMPB because we are not using the PWM signal
    EPwm5Regs.ETSEL.bit.SOCAEN = 1;  // enable SOCA
    EPwm5Regs.TBCTL.bit.CTRMODE = 0; // unfreeze, and enter up count mode

    init_EPWM2AB();
    init_EPWM8AB_RCServo();
    init_EPWM9A_Song();

    EALLOW;
    // write configurations for all ADCs ADCA, ADCB, ADCC, ADCD
    AdcaRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4
    AdcbRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4
    AdccRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4
    AdcdRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4
    AdcSetMode(ADC_ADCA, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    AdcSetMode(ADC_ADCB, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    AdcSetMode(ADC_ADCC, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    AdcSetMode(ADC_ADCD, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    // Set pulse positions to late
    AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcbRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdccRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcdRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    // power up the ADCs
    AdcaRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdcbRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdccRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdcdRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    // delay for 1ms to allow ADC time to power up
    DELAY_US(1000);

    // Select the channels to convert and end of conversion flag
    // Many statements commented out, To be used when using ADCA or ADCB
    // ADCA
    AdcaRegs.ADCSOC0CTL.bit.CHSEL = 2;     // SOC0 will convert Channel you choose Does not have to be A0
    AdcaRegs.ADCSOC0CTL.bit.ACQPS = 99;    // sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC0CTL.bit.TRIGSEL = 0xD; // EPWM5 ADCSOCA or another trigger you choose will trigger SOC0
    AdcaRegs.ADCSOC1CTL.bit.CHSEL = 3;     // SOC1 will convert Channel you choose Does not have to be A1
    AdcaRegs.ADCSOC1CTL.bit.ACQPS = 99;    // sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC1CTL.bit.TRIGSEL = 0xD; // EPWM5 ADCSOCA or another trigger you choose will trigger SOC1
    AdcaRegs.ADCINTSEL1N2.bit.INT1SEL = 1; // set to last SOC that is converted and it will set INT1 flag ADCA1
    AdcaRegs.ADCINTSEL1N2.bit.INT1E = 1;   // enable INT1 flag
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; // make sure INT1 flag is cleared

    //ADCB
    // AdcbRegs.ADCSOC0CTL.bit.CHSEL = 4; //SOC0 will convert Channel you choose Does not have to be B0
    // AdcbRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    // AdcbRegs.ADCSOC0CTL.bit.TRIGSEL = 0x11; // EPWM7 ADCSOCA or another trigger you choose will trigger SOC0
    // AdcbRegs.ADCINTSEL1N2.bit.INT1SEL = 0; //set to last SOC that is converted and it will set INT1 flag ADCB1
    // AdcbRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag, originally = 1 (need to set to 1 for non-DMA)
    // AdcbRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared
    // AdcbRegs.ADCINTSEL1N2.bit.INT1CONT = 1;     // Interrupt pulses regardless of flag state

    // ADCD
    AdcdRegs.ADCSOC0CTL.bit.CHSEL = 0; // set SOC0 to convert pin D0
    AdcdRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcdRegs.ADCSOC0CTL.bit.TRIGSEL = 0xD; // EPWM5 ADCSOCA will trigger SOC0
    AdcdRegs.ADCSOC1CTL.bit.CHSEL = 1; //set SOC1 to convert pin D1
    AdcdRegs.ADCSOC1CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcdRegs.ADCSOC1CTL.bit.TRIGSEL = 0xD; // EPWM5 ADCSOCA will trigger SOC1
    AdcdRegs.ADCINTSEL1N2.bit.INT1SEL = 1; //set to SOC1, the last converted, and it will set INT1 flag ADCD1
    AdcdRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcdRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared
    EDIS;

    init_DACs();
    setupSpib();
    init_eQEPs();

    // Enable CPU int1 which is connected to CPU-Timer 0, CPU int13
    // which is connected to CPU-Timer 1, and CPU int 14, which is connected
    // to CPU-Timer 2:  int 12 is for the SWI.
    IER |= M_INT1;
    IER |= M_INT6;
    IER |= M_INT8; // SCIC SCID
    IER |= M_INT9; // SCIA  CANB
    IER |= M_INT12;
    IER |= M_INT13;
    IER |= M_INT14;

    PieCtrlRegs.PIEIER1.bit.INTx1 = 1; // ADCA interrupt
    PieCtrlRegs.PIEIER1.bit.INTx6 = 1; // Enable ADCD1
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1; // Enable TINT0  Timer 0
    PieCtrlRegs.PIEIER12.bit.INTx9 = 1; // Enable SWI
    PieCtrlRegs.PIEIER6.bit.INTx3 = 1; // SPiB    
    PieCtrlRegs.PIEIER9.bit.INTx7 = 1; // Enable CANB
    CanbRegs.CAN_GLB_INT_EN.bit.GLBINT0_EN = 1; // Enable the CAN interrupt signal

    init_serialSCIB(&SerialB, 115200);
    init_serialSCIC(&SerialC, 115200);
    init_serialSCID(&SerialD, 115200);

    // Enable global Interrupts and higher priority real-time debug events
    EINT; // Enable Global interrupt INTM
    ERTM; // Enable Global realtime interrupt DBGM

    SetCANMessagesForIRSensor();

    // IDLE loop. Just sit and loop forever (optional):
    while (1) {
        if (UARTPrint == 1) {
            if (ReadPushButtons() == 0x0) {
                serial_printf(&SerialA, "Thres1: Area %.2f, Row %.2f, Column %.2f\r\n", Thres1_L[0],Thres1_L[1],Thres1_L[2]);
                serial_printf(&SerialA, "Thres2: Area %.2f, Row %.2f, Column %.2f\r\n", Thres2_L[0],Thres2_L[1],Thres2_L[2]);
            } else if (ReadPushButtons() == 0x1) {
                serial_printf(&SerialA,"%d, %d, %d    %d, %d,%d\n\r",accelx_raw,accely_raw,accelz_raw,gyrox_raw,gyroy_raw,gyroz_raw); 
                serial_printf(&SerialA,"D1 %.3f D2 %.3f\n\r",RightDistance,FrontDistance);
                serial_printf(&SerialA,"tilt %.3f gyro %.3f Left %.3f Right %.3f\n\r", tilt_value,gyro_value,LeftWheel,RightWheel);
                serial_printf(&SerialA,"PhiR for Segbot %.3f\n\r", PhiR);
            } else if (ReadPushButtons() == 0x2) {
                serial_printf(&SerialA,"ADCA2: %.3f ADCA3: %.3f\n\r", joy0, joy1);    
                serial_printf(&SerialA,"28027ADC1Value: %d, 28027ADC2Value: %d\n\r", dan28027adc1, dan28027adc2);
            } else if (ReadPushButtons() == 0x3) {
                serial_printf(&SerialA,"PYReceive: %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n\r", printPY1, printPY2, printPY3, printPY4, printPY5, printPY6, printPY7, printPY8);
            // } else if (ReadPushButtons() == 0x4) {

            } else if (ReadPushButtons() == 0x7) {
                serial_printf(&SerialA,"Compass??????:%.3f mx:%.3f my:%.3f mz:%.3f\r\n",compass_angle,mx,my,mz);           
            } else if (ReadPushButtons() == 0x8) {      
                serial_printf(&SerialA, "D1 %ld D2 %ld\n\r", dis_1, dis_3);
                serial_printf(&SerialA, " St1 %ld St2 %ld\n\r", measure_status_1, measure_status_3);
            }
            UARTPrint = 0;
        }

    }
}

// cpu_timer0_isr - CPU Timer0 ISR
__interrupt void cpu_timer0_isr(void) {
    numTimer0calls++;

    if (ReadPushButtons() == 0x0) {
        if (RobotState != pastRobotStateForLEDDisplay) {
            RobotStateLEDDisplayCount = 0;
        }
        if (RobotStateLEDDisplayCount == 50) { //State Tens Digit on for .25s
            displayLEDletter(RobotState/10);
        }
        if (RobotStateLEDDisplayCount == 100) { //State Ones Digit on for .25s
            displayLEDletter(RobotState%10);
        }
        if (RobotStateLEDDisplayCount >= 200) { // Repeat every second
            RobotStateLEDDisplayCount = 0;
        }
        
        RobotStateLEDDisplayCount++;
    } else if (ReadPushButtons() == 0x1) {
        SetLEDsAsBits(numRXB);  //figure out Camera TX issue??
    } else {
        displayLEDletter(ReadPushButtons());
    }

    pastRobotStateForLEDDisplay = RobotState; // check if State changes
    // Acknowledge this interrupt to receive more interrupts from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

// cpu_timer1_isr - CPU Timer1 ISR
__interrupt void cpu_timer1_isr(void) {
    numTimer1calls++;

    if (song_index < SONG_LENGTH) {
        EPwm9Regs.TBPRD = songarray[song_index];
        song_index++;
    } else {
        GPIO_SetupPinMux(16, GPIO_MUX_CPU1, 0);
    }
}

// cpu_timer2_isr CPU Timer2 ISR
__interrupt void cpu_timer2_isr(void) {

    numTimer2calls++;

}

int16_t spivalue1 = 0;
int16_t spivalue2 = 0;
int16_t spivalue3 = 0;
__interrupt void SPIB_isr(void) {
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    GpioDataRegs.GPASET.bit.GPIO9 = 1; // Pull CS high for DAN28027

    if (CurrentChip == MPU9250) {
        spivalue1 = SpibRegs.SPIRXBUF;
        accelx_raw = SpibRegs.SPIRXBUF;
        accely_raw = SpibRegs.SPIRXBUF;
        accelz_raw = SpibRegs.SPIRXBUF;
        spivalue2 = SpibRegs.SPIRXBUF;
        gyrox_raw = SpibRegs.SPIRXBUF;
        gyroy_raw = SpibRegs.SPIRXBUF;
        gyroz_raw = SpibRegs.SPIRXBUF;
        spivalue3 = SpibRegs.SPIRXBUF;
        mx_raw = SpibRegs.SPIRXBUF;
        my_raw = SpibRegs.SPIRXBUF;
        mz_raw = SpibRegs.SPIRXBUF;

        accelx = accelx_raw * (4.0 / 32767.0);
        accely = accely_raw * (4.0 / 32767.0);
        accelz = accelz_raw * (4.0 / 32767.0);

        gyrox = gyrox_raw * (250.0 / 32767.0);
        gyroy = gyroy_raw * (250.0 / 32767.0);
        gyroz = gyroz_raw * (250.0 / 32767.0);

        mx = (((float)(mx_raw)) * 1.0 / 1.0);
        my = (((float)(my_raw)) * 1.0 / 1.0);
        mz = (((float)(mz_raw)) * 1.0 / 1.0);

        mx = mx - mx_offset; // Add in the offset from calibration
        my = my - my_offset; // Add in the offset from calibration
        // mz = mz - mz_offset; //Add in the offset from calibration

        // Use arctan to get compass angle
        if (my < 0) {
            compass_angle = 270.0 - (((float)atan((mx / my))) * 180.0 / PI);
        } else if (my > 0) {
            compass_angle = 90.0 - (((float)atan((mx / my))) * 180.0 / PI);
        } else if ((my == 0) && (mx < 0)) {
            compass_angle = 180.0;
        }
        if ((my == 0) && (mx > 0)) {
            compass_angle = 0.0;
        }

        // Code to be copied into SPIB_ISR interrupt function after the IMU measurements have been collected.
        if (calibration_state == 0) {
            calibration_count++;
            if (calibration_count == 2000) {
                calibration_state = 1;
                calibration_count = 0;
            }
        } else if (calibration_state == 1) {
            accelx_offset += accelx;
            accely_offset += accely;
            accelz_offset += accelz;
            gyrox_offset += gyrox;
            gyroy_offset += gyroy;
            gyroz_offset += gyroz;
            calibration_count++;
            if (calibration_count == 2000) {
                calibration_state = 2;
                accelx_offset /= 2000.0;
                accely_offset /= 2000.0;
                accelz_offset /= 2000.0;
                gyrox_offset /= 2000.0;
                gyroy_offset /= 2000.0;
                gyroz_offset /= 2000.0;
                calibration_count = 0;
                doneCal = 1;
            }
        } else if (calibration_state == 2) {
            accelx -= (accelx_offset);
            accely -= (accely_offset);
            accelz -= (accelz_offset - accelzBalancePoint);
            gyrox -= gyrox_offset;
            gyroy -= gyroy_offset;
            gyroz -= gyroz_offset;
            /*--------------Kalman Filtering code
             * start---------------------------------------------------------------------*/
            float tiltrate = (gyrox * PI) / 180.0; // rad/s
            float pred_tilt, z, y, S;
            // Prediction Step
            pred_tilt = kalman_tilt + T * tiltrate;
            pred_P = kalman_P + Q;
            // Update Step
            z = -accelz; // Note the negative here due to the polarity of AccelZ
            y = z - pred_tilt;
            S = pred_P + R;
            kalman_K = pred_P / S;
            kalman_tilt = pred_tilt + kalman_K * y;
            kalman_P = (1 - kalman_K) * pred_P;

            numSPIBcalls++;
            // Kalman Filter used
            tilt_array[numSPIBcalls] = kalman_tilt;
            gyro_array[numSPIBcalls] = tiltrate;
            LeftWheelArray[numSPIBcalls] = readEncLeft();
            RightWheelArray[numSPIBcalls] = readEncRight();

            if (numSPIBcalls >= 3) { // should never be greater than 3
                tilt_value = (tilt_array[0] + tilt_array[1] + tilt_array[2] + tilt_array[3]) / 4.0;
                gyro_value = (gyro_array[0] + gyro_array[1] + gyro_array[2] + gyro_array[3]) / 4.0;
                LeftWheel = (LeftWheelArray[0] + LeftWheelArray[1] + LeftWheelArray[2] + LeftWheelArray[3]) / 4.0;
                RightWheel = (RightWheelArray[0] + RightWheelArray[1] + RightWheelArray[2] + RightWheelArray[3]) / 4.0;
                numSPIBcalls = -1;

                PieCtrlRegs.PIEIFR12.bit.INTx9 = 1; // Manually cause the interrupt for the SWI
            }
        }

        LEDBlinkCount++;

        if ((LEDBlinkCount % 200) == 0) {
            if (doneCal == 0) {
                GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1; // Blink Blue LED while calibrating
            }
            GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1; // Always Block Red LED
            if (UARTPrint == 0) {
                UARTPrint = 1; // Tell While loop to print
            }            
        }
    } else if (CurrentChip == DAN28027) {
        DAN28027Garbage = SpibRegs.SPIRXBUF;
        dan28027adc1 = SpibRegs.SPIRXBUF;
        dan28027adc2 = SpibRegs.SPIRXBUF;
        CurrentChip = MPU9250;
        SpibRegs.SPIFFCT.bit.TXDLY = 0;
    }
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}

//adcd1 pie interrupt
__interrupt void ADCD_ISR (void) {
   adcd0result = AdcdResultRegs.ADCRESULT0;
   adcd1result = AdcdResultRegs.ADCRESULT1;

   // Here covert ADCIND0 to volts
   adcd0volts = adcd0result*(3.0/4096.0);
   adcd1volts = adcd1result*(3.0/4096.0);

   // Here write voltages value to DACA
   setDACA(adcd0volts);

   numADCDcalls++;
   AdcdRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //clear interrupt flag
   PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

void setupSpib(void) // Call this function in main() somewhere after the DINT; line of code.
{
    int16_t temp = 0;
    
    GPIO_SetupPinMux(9, GPIO_MUX_CPU1, 0);               // Set as GPIO9 and used as DAN28027 SS
    GPIO_SetupPinOptions(9, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO9 an Output Pin
    GpioDataRegs.GPASET.bit.GPIO9 = 1;                   // Initially Set GPIO9/SS High so DAN28027 is not selected

    GPIO_SetupPinMux(66, GPIO_MUX_CPU1, 0);               // Set as GPIO66 and used as MPU-9250 SS
    GPIO_SetupPinOptions(66, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO66 an Output Pin
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;                   // Initially Set GPIO66/SS High so MPU-9250 is not selected

    GPIO_SetupPinMux(63, GPIO_MUX_CPU1, 15); // Set GPIO63 pin to SPISIMOB
    GPIO_SetupPinMux(64, GPIO_MUX_CPU1, 15); // Set GPIO64 pin to SPISOMIB
    GPIO_SetupPinMux(65, GPIO_MUX_CPU1, 15); // Set GPIO65 pin to SPICLKB

    EALLOW;
    GpioCtrlRegs.GPBPUD.bit.GPIO63 = 0; // Enable Pull-ups on SPI PINs Recommended by TI for SPI Pins
    GpioCtrlRegs.GPCPUD.bit.GPIO64 = 0;
    GpioCtrlRegs.GPCPUD.bit.GPIO65 = 0;
    GpioCtrlRegs.GPBQSEL2.bit.GPIO63 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    GpioCtrlRegs.GPCQSEL1.bit.GPIO64 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    GpioCtrlRegs.GPCQSEL1.bit.GPIO65 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    EDIS;

    SpibRegs.SPICCR.bit.SPISWRESET = 0; // Put SPI in Reset
    SpibRegs.SPICTL.bit.CLK_PHASE = 1;    // This happens to be the mode for both the DAN28027 and
    SpibRegs.SPICCR.bit.CLKPOLARITY = 0;  // The MPU-9250, Mode 01.
    SpibRegs.SPICTL.bit.MASTER_SLAVE = 1; // Set to SPI Master
    SpibRegs.SPICCR.bit.SPICHAR = 0xF;    // Set to transmit and receive 16-bits each write to SPITXBUF
    SpibRegs.SPICTL.bit.TALK = 1;         // Enable transmission
    SpibRegs.SPIPRI.bit.FREE = 1;         // Free run, continue SPI operation
    SpibRegs.SPICTL.bit.SPIINTENA = 0;    // Disables the SPI interrupt

    SpibRegs.SPIBRR.bit.SPI_BIT_RATE = 49; // Set SCLK bit rate to 1 MHz so 1us period. SPI base clock is
    // 50MHZ. And this setting divides that base clock to create SCLK's period
    SpibRegs.SPISTS.all = 0x0000; // Clear status flags just in case they are set for some reason
    SpibRegs.SPIFFTX.bit.SPIRST = 1;     // Pull SPI FIFO out of reset, SPI FIFO can resume transmit or receive.
    SpibRegs.SPIFFTX.bit.SPIFFENA = 1;   // Enable SPI FIFO enhancements
    SpibRegs.SPIFFTX.bit.TXFIFO = 0;     // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFTX.bit.TXFFINTCLR = 1; // Write 1 to clear SPIFFTX[TXFFINT] flag just in case it is set
    SpibRegs.SPIFFRX.bit.RXFIFORESET = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1;  // Write 1 to clear SPIFFRX[RXFFOVF] just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1;  // Write 1 to clear SPIFFRX[RXFFINT] flag just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFIENA = 1;    // Enable the RX FIFO Interrupt. RXFFST >= RXFFIL
    SpibRegs.SPIFFCT.bit.TXDLY = 0;
    SpibRegs.SPICCR.bit.SPISWRESET = 1; // Pull the SPI out of reset
    SpibRegs.SPIFFTX.bit.TXFIFO = 1;      // Release transmit FIFO from reset.
    SpibRegs.SPIFFRX.bit.RXFIFORESET = 1; // Re-enable receive FIFO operation
    SpibRegs.SPICTL.bit.SPIINTENA = 1;    // Enables SPI interrupt. !! I don't think this is needed. Need to Test
    SpibRegs.SPIFFRX.bit.RXFFIL = 16; // Interrupt Level to 16 words or more received into FIFO causes interrupt. This
                                      // is just the initial setting for the register. Will be changed below

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low
    SpibRegs.SPITXBUF = (0x1300 | 0x0000);
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    SpibRegs.SPITXBUF = (0x0000 | 0x0013);
    SpibRegs.SPITXBUF = (0x0200 | 0x0000);
    SpibRegs.SPITXBUF = (0x0800 | 0x0006);
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    // wait for the correct number of 16-bit values to be received into the RX FIFO
    while (SpibRegs.SPIFFRX.bit.RXFFST != 7)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low
    SpibRegs.SPITXBUF = (0x2300 | 0x0000);
    SpibRegs.SPITXBUF = (0x4000 | 0x008C);
    // for compass
    SpibRegs.SPITXBUF = (0x0100 | 0x00D8);
    SpibRegs.SPITXBUF = (0x0C00 | 0x000A);
    while (SpibRegs.SPIFFRX.bit.RXFFST != 4)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x2A00 | 0x0081);
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x3800 | 0x0001); // 0x3800
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x3A00 | 0x0001); // 0x3A00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6400 | 0x0001); // 0x6400
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6700 | 0x0003); // 0x6700
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6A00 | 0x0020); // 0x6A00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6B00 | 0x0001); // 0x6B00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7500 | 0x0071); // 0x7500
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7700 | 0x00EB); // 0x7700
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7800 | 0x0012); // 0x7800
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7A00 | 0x0010); // 0x7A00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7B00 | 0x00FA); // 0x7B00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7D00 | 0x0021); // 0x7D00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7E00 | 0x0050); // 0x7E00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(50);
    
    // Clear SPIB interrupt source just in case it was issued due to any of the above initializations.
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}

// SWI_isr,  Using this interrupt as a Software started interrupt
__interrupt void SWI_isr(void) {

    // These three lines of code allow SWI_isr, to be interrupted by other interrupt functions
    // making it lower priority than all other Hardware interrupts.
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
    asm("       NOP"); // Wait one cycle
    EINT;              // Clear INTM to enable interrupts

    // Insert SWI ISR Code here.......
    if (measure_status_1 == 0) {
        RightDistance = dis_1;
    } else {
        RightDistance = 1400;
    }
    if (measure_status_3 == 0) {
        FrontDistance = dis_3;
    } else {
        FrontDistance = 1400;
    }

    VLeftK = (LeftWheel - LeftWheel_1) / 0.004;
    VRightK = (RightWheel - RightWheel_1) / 0.004;
    VLeftK = VLeftK * Rwh;   // meters per second
    VRightK = VRightK * Rwh; // meters per second

    PhiR = Rwh / Wr * (RightWheel - LeftWheel);
    dotThetaAvg = 0.5 * (VLeftK + VRightK); // VLeftK and VRightK are in meters/s
    dotxRk = dotThetaAvg*cos(PhiR);
    dotyRk = dotThetaAvg*sin(PhiR);
    xRk = xRk_1 + (dotxRk + dotxRk_1) * 0.002;
    yRk = yRk_1 + (dotyRk + dotyRk_1) * 0.002;

    LeftVelFilt = 0.6*LeftVelFilt_1 + 100*LeftWheel - 100*LeftWheel_1;
    RightVelFilt = 0.6*RightVelFilt_1 + 100*RightWheel - 100*RightWheel_1;
    gyrorate_dot = 0.6*gyrorate_dot_1 + 100*gyro_value - 100*gyro_value_1;
    
    ubal = -K1*tilt_value - K2*gyro_value - K3*(LeftVelFilt + RightVelFilt)/2.0 - K4*gyrorate_dot;

    // Make sure this function is called every time in this function even if you decide not to use its vref and turn
    // uses xy code to step through an array of positions
    if (xy_control(&Segbot_refSpeed, &turnrate, .5, xRk, yRk, robotdest[statePos].x, robotdest[statePos].y, PhiR,
                    0.25 * 0.3048, 0.5 * 0.3048)) {
        statePos = (statePos + 1) % NUMWAYPOINTS;
    }
    // May or may not need this saturation
    // if (turnrate > turnSatXYControl) {
    //     turnrate = turnSatXYControl;
    // }
    // if (turnrate < -turnSatXYControl) {
    //     turnrate = -turnSatXYControl;
    // }

    // state machine
    switch (RobotState) {
    case 5: //xy
        // RobotState 5 is the xy following.

        // if statements deciding to stay in this state or go to another state the next call of SWI_isr()
        if (FrontDistance < 350) {
            Segbot_refSpeed = 2.0;
            checkfronttally++;
            if (checkfronttally > 78) { // check if FrontDistance < 300mm for 312ms
                RobotState = 10;
                StateMachineDelayCount = 0;
            }
        } else {
            checkfronttally = 0;
        }

        break;
    case 10: //stop robot move RCservos to one position
        StateMachineDelayCount++;
        Segbot_refSpeed = 0.0;
        turnrate = 0.0;
        setEPWM8A_RCServo(45.0);
        setEPWM8B_RCServo(-45.0);

        // if statements deciding to stay in this state or go to another state the next call of SWI_isr()
        if (StateMachineDelayCount > (2500/4)) { //delay for 2.5 seconds
            RobotState = 12;
            StateMachineDelayCount = 0;
        }

        break;        
    case 12: //stop robot move RCservos to position two
        StateMachineDelayCount++;
        Segbot_refSpeed = 0.0;
        turnrate = 0.0;
        setEPWM8A_RCServo(-60.0);
        setEPWM8B_RCServo(15.0);

        // if statements deciding to stay in this state or go to another state the next call of SWI_isr()
        if (StateMachineDelayCount > (1500/4)) { //delay for 1.5 seconds
            RobotState = 15;
            RightWallFollowtime = 0;
            right_wall_follow_state = 1;
        }

        break;        
    case 15:
        if (right_wall_follow_state == 0) {
            turnrate = KpWallFollow * (RightDesired - RightDistance);
            Segbot_refSpeed = RightWallFollow_VelRight;
            if (FrontDistance < RightWallFollow_Threshold1) {
                right_wall_follow_state = 1;
            }
        } else if (right_wall_follow_state == 1) {
            turnrate = KpFrontwall * (1400 - FrontDistance);
            Segbot_refSpeed = RightWallFollow_VelFront;
            if (FrontDistance > RightWallFollow_Threshold2) {
                right_wall_follow_state = 0;
            }
        }
        // may or may not need this
        // if (turnrate > turnSatWallfollow) {
        //     turnrate = turnSatWallfollow;
        // }
        // if (turnrate < -turnSatWallfollow) {
        //     turnrate = -turnSatWallfollow;
        // }

        RightWallFollowtime++;

        // if statements deciding to stay in this state or go to another state the next call of SWI_isr()
        if ( (RightWallFollowtime > 5000/4) && (FrontDistance > 700) ) {
            RobotState = 5;
            checkfronttally = 0;
        }

        break;
    case 20:
        // put other state here and below with different case numbers.
        // Vref = ?????
        // turn = ?????

        // if statements deciding to stay in this state or go to another state the next call of SWI_isr()

        break;
    // case 25:
        // etc.
        // Vref = ?????
        // turn = ?????

        // if statements deciding to stay in this state or go to another state the next call of SWI_isr()

    //     break;        
    default:
        // probably nothing here

        break;
    }

    if (numSWIcalls < 12000/4) {    // give time, 12seconds, for you to move the Segbot
        turnrate = 0;               // to its balance position and turned on.
        Segbot_refSpeed = 0;        // easier to put this here because it needs to be done
    }                               // each time you turn on the Segbot

    WhlDiff = RightWheel - LeftWheel;
    if (turnrate > 4) {
        turnrate = 4;
    }
    if (turnrate < -4) {
        turnrate = -4;
    }
    turnref = turnref_1 + (turnrate + turnrate_1)*0.002;
    errorDiff = turnref - WhlDiff;

    intDiff = intDiff_1 + (errorDiff+errorDiff_1)*0.002;

    vel_WhlDiff = 0.3333*vel_WhlDiff_1 + 166.6667*(WhlDiff-WhlDiff_1);

    turn_Ceffort = KpDiff*errorDiff + KiDiff*intDiff - KdDiff*vel_WhlDiff;

    if (turn_Ceffort > 4) {
        turn_Ceffort = 4;
        intDiff = intDiff_1;
    }
    if (turn_Ceffort < -4) {
        turn_Ceffort = -4;
        intDiff = intDiff_1;
    }
    
    eSpeed = (Segbot_refSpeed - (LeftVelFilt + RightVelFilt)/2.0);
    IK_eSpeed = IK_eSpeed_1 + (eSpeed + eSpeed_1)*.002;

    ForwardBackwardCommand = KpSpeed*eSpeed + KiSpeed*IK_eSpeed;

    if (fabs(ForwardBackwardCommand) > 3) {
        IK_eSpeed = IK_eSpeed_1;
    }
    if (ForwardBackwardCommand > 4) {
        ForwardBackwardCommand = 4;
    }
    if (ForwardBackwardCommand < -4) {
        ForwardBackwardCommand = -4;
    }
    uRight = ubal/2.0 + turn_Ceffort - ForwardBackwardCommand;
    uLeft = ubal/2.0 - turn_Ceffort - ForwardBackwardCommand;
    
    // save past states for next 4ms call of SWI
    yRk_1 = yRk;
    xRk_1 = xRk;
    dotxRk_1 = dotxRk;
    dotyRk_1 = dotyRk;
    LeftWheel_1 = LeftWheel;
    RightWheel_1 = RightWheel;
    eSpeed_1 = eSpeed;
    IK_eSpeed_1 = IK_eSpeed;
    WhlDiff_1 = WhlDiff;
    errorDiff_1 = errorDiff;
    turnrate_1 = turnrate;
    intDiff_1 = intDiff;
    vel_WhlDiff_1 = vel_WhlDiff_1;
    turnref_1 = turnref;
    LeftVelFilt_1 = LeftVelFilt;
    RightVelFilt_1 = RightVelFilt;
    gyro_value_1 = gyro_value;
    gyrorate_dot_1 = gyrorate_dot;

    setEPWM2A(uRight);
    setEPWM2B(uLeft);
    setF28027EPWM1A(uRight); // for 28027 PWM output Ask TA why you would use this
    setF28027EPWM1B(uLeft);

    if (NewCAMDataThreshold1 == 1) {
        NewCAMDataThreshold1 = 0;
        Thres1_L[0] = fromCAMvaluesThreshold1[0];
        Thres1_L[1] = fromCAMvaluesThreshold1[1];
        Thres1_L[2] = fromCAMvaluesThreshold1[2];
        Thres1_M[0] = fromCAMvaluesThreshold1[3];
        Thres1_M[1] = fromCAMvaluesThreshold1[4];
        Thres1_M[2] = fromCAMvaluesThreshold1[5];
        Thres1_S[0] = fromCAMvaluesThreshold1[6];
        Thres1_S[1] = fromCAMvaluesThreshold1[7];
        Thres1_S[2] = fromCAMvaluesThreshold1[8];
    }
    if (NewCAMDataThreshold2 == 1) {
        NewCAMDataThreshold2 = 0;
        Thres2_L[0] = fromCAMvaluesThreshold2[0];
        Thres2_L[1] = fromCAMvaluesThreshold2[1];
        Thres2_L[2] = fromCAMvaluesThreshold2[2];
        Thres2_M[0] = fromCAMvaluesThreshold2[3];
        Thres2_M[1] = fromCAMvaluesThreshold2[4];
        Thres2_M[2] = fromCAMvaluesThreshold2[5];
        Thres2_S[0] = fromCAMvaluesThreshold2[6];
        Thres2_S[1] = fromCAMvaluesThreshold2[7];
        Thres2_S[2] = fromCAMvaluesThreshold2[8];
    }    
    if (NewPYData == 1) {
        NewPYData = 0;
        printPY1 = fromPYvalues[0];
        printPY2 = fromPYvalues[1];
        printPY3 = fromPYvalues[2];
        printPY4 = fromPYvalues[3];
        printPY5 = fromPYvalues[4];
        printPY6 = fromPYvalues[5];
        printPY7 = fromPYvalues[6];
        printPY8 = fromPYvalues[7];
    }

    if ((numSWIcalls % 13) == 0) { // Send to Python every 13*4ms = 52ms
        DataToPython.floatData[0] = xRk;
        DataToPython.floatData[1] = yRk;
        // DataToPython.floatData[2] = PhiR;
        DataToPython.floatData[2] = PhiR;
        DataToPython.floatData[3] = turnrate;
        DataToPython.floatData[4] = Segbot_refSpeed;
        DataToPython.floatData[5] = (float)numSWIcalls;
        DataToPython.floatData[6] = (float)numSWIcalls * 4.0;
        DataToPython.floatData[7] = printPY8;
        PYsenddata[0] = '*'; // header for PYdata
        PYsenddata[1] = '$';
        for (int i = 0; i < PYNUM_TOFROM_FLOATS * 4; i++) {
            if (i % 2 == 0) {
                PYsenddata[i + 2] = DataToPython.rawData[i / 2] & 0xFF;
            } else {
                PYsenddata[i + 2] = (DataToPython.rawData[i / 2] >> 8) & 0xFF;
            }
        }
        serial_sendSCID(&SerialD, PYsenddata, 4 * PYNUM_TOFROM_FLOATS + 2);
    }

    SpibRegs.SPIFFCT.bit.TXDLY = 16;  // Ask TA if you should use DAN28027 PWM
    CurrentChip = DAN28027;
    SpibRegs.SPIFFRX.bit.RXFFIL = 3;
    GpioDataRegs.GPACLEAR.bit.GPIO9 = 1;
    SpibRegs.SPITXBUF = 0x00DA;
    SpibRegs.SPITXBUF = EPwm1A_F28027;
    SpibRegs.SPITXBUF = EPwm1B_F28027;

    numSWIcalls++;

    DINT; // No code after this statement
}

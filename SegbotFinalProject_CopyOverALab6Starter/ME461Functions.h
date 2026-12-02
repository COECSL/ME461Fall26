
int16_t ReadPushButtons(void);
void setF28027EPWM1A(float controleffort);
void setF28027EPWM1B(float controleffort);
extern int16_t EPwm1A_F28027;
extern int16_t EPwm1B_F28027;
#define MPU9250 1
#define DAN28027 2
extern int16_t CurrentChip;
extern int16_t DAN28027Garbage;
extern int16_t dan28027adc1;
extern int16_t dan28027adc2;

void setEPWM8A_RCServo(float angle);
void setEPWM8B_RCServo(float angle);
void setDACA(float dacouta0);
void setDACB(float dacouta1);
void init_eQEPs(void);
float readEncLeft(void);
float readEncRight(void);
void setEPWM2A(float controleffort);
void setEPWM2B(float controleffort);
void SetME461Gpios(void);
void init_EPWM2AB(void);
void init_EPWM8AB_RCServo(void);
void init_EPWM9A_Song(void);
void init_DACs(void);
void SetLEDsAsBits(uint16_t LED16bits);

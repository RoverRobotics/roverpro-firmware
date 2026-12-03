/* extracted from device_robot_motor.c -- do not edit */
#include "ol_stubs.h"
void GetCurrent(int Channel)
{
 	long temp=0;
 	int i;
 	//read the AD value
 	for(i=0;i<SampleLength;i++)
 	{
 	 	temp+=MotorCurrentAD[(int)Channel][i];
 	}
 	//average and save the value
 	temp>>=ShiftBits;//temp1/SampleLength
 	RealTimeCurrent[Channel]=temp;
 	Current4Control[Channel][Current4ControlPointer[Channel]]=temp;
 	Current4ControlPointer[Channel]++;
 	Current4ControlPointer[Channel]&=7;
}
void GetControlCurrent(int Channel)
{
 	long temp=0;
 	int i;
 	for(i=0;i<8;i++)
 	{
 		temp+=Current4Control[Channel][i];
 	}
 	temp>>=3;
 	ControlCurrent[Channel]=temp;
}
void current_fb_block(void)
{
  int i;
 	if(CurrentFBTimerExpired==True)
 	{
 	 	//clear CurrentFBTimerExpired
 	 	CurrentFBTimerExpired=False;
 	 	CurrentFBTimerEnabled=True;
 		for(i=0;i<3;i++)
 		{
 			GetCurrent(i);
 		}
 		TotalCurrent=RealTimeCurrent[LMotor]+RealTimeCurrent[RMotor]+RealTimeCurrent[Flipper];
		//printf("\nTotal Current%ld:\n",TotalCurrent);
 	}
}

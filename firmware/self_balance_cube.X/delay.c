#include <p32xxxx.h>

void initDelay(){
   T8CON=0x8028; 
}

void delay_10us(void){
    TMR8=0;
    while (TMR8<250);
}

void delay_100us(void){
    TMR8=0;
    while (TMR8<2500);
}

void delay_ms(int a){
    for (int i=0;i<a;i++){
        TMR8=0;
        while (TMR8<25000);
    }
}

void delay_s(int a){
  for (int i=0;i<a;i++){
        TMR8=0;
        TMR9=0;
        while (TMR8<30784 || TMR9<381);
    }  
}

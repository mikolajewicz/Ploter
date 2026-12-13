#pragma once
struct Servo{
 int position=0;
 void setPeriodHertz(int){}
 void attach(int,int,int){}
 void write(int a){position=a;}
};

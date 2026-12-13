#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif
#include "Arduino.h"
#include "../src/main.cpp"
#include "../src/CommunicationManager.cpp"
#include "../src/GCodeInterpreter.cpp"
#include "../src/GCodePreogram.cpp"
#include "../src/GCodeStorage.cpp"
#include "../src/Homing.cpp"
#include "../src/HomingSequence.cpp"
#include "../src/kinematics.cpp"
#include "../src/MotionExecutor.cpp"
#include "../src/MotionManager.cpp"
#include "../src/MotorDriver.cpp"
#include "../src/ParametricCurve.cpp"
#include "../src/PenController.cpp"
#include "../src/PlotterController.cpp"
#include "../src/SerialCommandHandler.cpp"
#include "../src/SynchronizedMotionExecutor.cpp"
#include "../src/TrajectoryGenerator.cpp"

NetworkManager networkManager;
void NetworkManager::begin(){}
void NetworkManager::maintainWiFi(){}
void NetworkManager::otaTask(void*){}

// Model wyjść GPIO. Po resecie zakładamy ramiona w pozycji po HOME.
// Pierwsza procedura nadal musi wykryć oba krańce na sygnałach DIAG.
namespace {
constexpr double stepsPerDegree = stepsPerRevolution/360.0;
const long stopSteps=std::lround(101.0*stepsPerDegree);
long pos1=std::lround(HOME_ANGLE_M1*stepsPerDegree);
long pos2=std::lround(HOME_ANGLE_M2*stepsPerDegree);
bool pins[64]{};
}
void digitalWrite(int pin,int level){
 if(level && !pins[pin]){
  if(pin==STEP1_PIN)pos1+=pins[DIR1_PIN]?-1:1;
  if(pin==STEP2_PIN)pos2+=pins[DIR2_PIN]?-1:1;
 }
 pins[pin]=level;
}
int digitalRead(int pin){
 if(pin==DIAG1_PIN)return pos1<=-stopSteps;
 if(pin==DIAG2_PIN)return pos2>=stopSteps;
 return pins[pin];
}

int main(){
#ifdef _WIN32
 _setmode(_fileno(stdin),_O_BINARY);
 _setmode(_fileno(stdout),_O_BINARY);
#endif
 std::cin.tie(nullptr);
 setup();
 uint64_t deadline=czas_us;
 std::cout<<"\n@READY\n"<<std::flush;
 // Liczba mikrosekund i liczba bajtów. Treść komend USB bez zmian.
 uint64_t delta, size;
 while(std::cin>>delta>>size){
  if(std::cin.get()!='\n'||delta>10000000||size>67108864)return 2;
  for(uint64_t i=0;i<size;++i){
   int b=std::cin.get();
   if(b==EOF)return 3;
   Serial.in.push_back(static_cast<unsigned char>(b));
  }
  deadline+=delta;
  while(czas_us<deadline){
   loop();
   if(motionManager.isPlanning()){
    try{planTask(planArg);}catch(const Blocked&){}
   }
   // USB emituje odpowiedź bezpośrednio przez Serial. Usuń kopie przeznaczone dla TCP.
   if(!tcpResponses->data.empty())xQueueReset(tcpResponses);
   if(!tcpPosition->data.empty())xQueueReset(tcpPosition);
   ++czas_us;
  }
  std::cout<<"\n@DONE "<<czas_us<<'\n'<<std::flush;
 }
}

#pragma once
#include <Arduino.h>
// Kooperacyjny model: po przebiegu loop() planner opróżnia kolejkę i blokuje się.
using BaseType_t=int;
using TaskHandle_t=void*;
using SemaphoreHandle_t=void*;
constexpr int pdTRUE=1,pdPASS=1,portMAX_DELAY=-1;
struct Queue{
 size_t limit,width;
 std::deque<std::vector<unsigned char>> data;
};
using QueueHandle_t=Queue*;
inline std::deque<Queue> queues;
inline Queue* xQueueCreate(size_t n,size_t width){
 queues.push_back({n,width,{}});return &queues.back();
}
struct Blocked{};
inline int xQueueReceive(Queue* q,void* dest,int wait){
 if(q->data.empty()){if(wait==portMAX_DELAY)throw Blocked{};return 0;}
 memcpy(dest,q->data.front().data(),q->width);q->data.pop_front();return 1;
}
inline int xQueueSend(Queue* q,const void* src,int){
 if(q->data.size()>=q->limit)return 0;
 auto p=static_cast<const unsigned char*>(src);
 q->data.emplace_back(p,p+q->width);return 1;
}
inline int xQueueSendToFront(Queue* q,const void* src,int){
 if(q->data.size()>=q->limit)return 0;
 auto p=static_cast<const unsigned char*>(src);
 q->data.emplace_front(p,p+q->width);return 1;
}
inline void xQueueReset(Queue* q){q->data.clear();}
inline int xQueueOverwrite(Queue* q,const void* src){xQueueReset(q);return xQueueSend(q,src,0);}
inline void* xSemaphoreCreateMutex(){return &queues;}
inline void xSemaphoreTake(bool,int){}
inline void xSemaphoreGive(bool){}
using TaskFn=void(*)(void*);
inline TaskFn planTask=nullptr;
inline void* planArg=nullptr;
inline int xTaskCreatePinnedToCore(TaskFn fn,const char*,int,void* arg,int,TaskHandle_t* dst,int){
 if(dst){planTask=fn;planArg=arg;*dst=arg;}return pdPASS;
}
inline int pdMS_TO_TICKS(int v){return v;}
inline void vTaskDelay(int){throw Blocked{};}

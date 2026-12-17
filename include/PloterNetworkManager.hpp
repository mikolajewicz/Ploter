#pragma once

class PloterNetworkManager
{
public:
    void begin();
    void maintainWiFi();
    static void otaTask(void* parameter);
};

extern PloterNetworkManager networkManager;

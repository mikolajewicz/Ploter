#include "PlotterController.hpp"

#include "CommunicationManager.hpp"
#include "MotorDriver.hpp"
#include "MotionManager.hpp"
#include "HomingSequence.hpp"
#include "PenController.hpp"
#include "GCodeProgram.hpp"
#include "SerialCommandHandler.h"
#include "ParametricCurve.hpp"

#include <cstdio>
#include <cstring>
#include <strings.h>

PlotterController::PlotterController(
    MotorDriver& motor1,
    MotorDriver& motor2,
    MotionManager& motionManager,
    HomingSequence& homingSequence,
    PenController& pen,
    GCodeProgram& gcodeProgram,
    SerialCommandHandler& commandHandler
)
    : motor1_(motor1),
      motor2_(motor2),
      motionManager_(motionManager),
      homingSequence_(homingSequence),
      pen_(pen),
      gcodeProgram_(gcodeProgram),
      commandHandler_(commandHandler)
{
}

void PlotterController::processCommands()
{
    TcpCommand command = {};

    // Zachowujemy dotychczasowa kolejnosc: jedna komenda ogolna...
    if (tcpCommands != nullptr &&
        xQueueReceive(tcpCommands, &command, 0) == pdTRUE)
    {
        if (strcasecmp(command.text, "START") == 0)
        {
            if (!started_)
            {
                motor1_.enable();
                motor2_.enable();
                started_ = true;
            }
            sendResponse("MOTORS ENABLED");
        }
        else if (strcasecmp(command.text, "STATE") == 0)
        {
            if (!started_) sendResponse("MOTORS DISABLED");
            else if (motionManager_.curveActive()) sendResponse("STATE CURVE");
            else if (homingSequence_.isActive()) sendResponse("STATE HOMING");
            else if (homingSequence_.isReady()) sendResponse("STATE READY");
            else sendResponse("STATE STARTED");
        }
        else if (motionManager_.curveActive() && strcasecmp(command.text, "stop") != 0
                 && strcmp(command.text, "DISABLE") != 0)
        {
            sendResponse("ERR CURVE BUSY");
        }
        else if (strcmp(command.text, "CURVE_RUN") == 0 ||
                 strcmp(command.text, "CURVE_RUN DRAW") == 0 ||
                 strcmp(command.text, "CURVE_RUN TEST") == 0)
        {
            const bool draw = strcmp(command.text, "CURVE_RUN DRAW") == 0 ||
                (strcmp(command.text, "CURVE_RUN") == 0 && pen_.isDown());
            if (!started_) sendResponse("ERR START REQUIRED");
            else if (!homingSequence_.isReady()) sendResponse("ERR HOME REQUIRED");
            else if (!curveValid_) sendResponse("ERR CURVE SEND FIRST");
            else if (gcodeProgram_.isRunning() || homingSequence_.isActive())
                sendResponse("ERR CURVE BUSY");
            else if (!motionManager_.startCurve(curve_, draw))
                sendResponse("ERR CURVE CHECK START POSITION, TIME OR MOTORS");
            else sendResponse("CURVE RUN STARTED");
        }
        else if (strncmp(command.text, "CURVE ", 6) == 0)
        {
            curveValid_ = false;
            // Sam zapis wzorów w RAM jest dostępny również przed START.
            // Nie zmieniamy wielkości liter, t i T mają inne znaczenie.
            if (gcodeProgram_.isRunning() || homingSequence_.isActive())
            {
                sendResponse("ERR CURVE BUSY");
            }
            else if (curve_.compileCommand(command.text))
            {
                curveValid_ = true;
                sendResponse("CURVE OK");
            }
            else
            {
                char response[96];
                std::snprintf(response, sizeof(response), "ERR CURVE %s", curve_.error());
                sendResponse(response);
            }
        }
        else if (strcmp(command.text, "GCODE_RUN") == 0)
        {
            if (!started_) sendResponse("ERR START REQUIRED");
            else if (!homingSequence_.isReady())
            {
                sendResponse("ERR GCODE HOME");
            }
            else if (!gcodeProgram_.start())
            {
                sendResponse("ERR GCODE RUN");
            }
        }
        else if (strcasecmp(command.text, "stop") == 0)
        {
            stop();
        }
        else if (strcmp(command.text, "DISABLE") == 0)
        {
            stop();

            started_ = false;
            motor1_.disable();
            motor2_.disable();
            homingSequence_.reset();
            pen_.up();

            sendResponse("MOTORS DISABLED");
        }
        else if (!started_ && strcasecmp(command.text, "help") != 0 &&
                 strcasecmp(command.text, "m1 status") != 0 &&
                 strcasecmp(command.text, "m2 status") != 0)
        {
            sendResponse("ERR START REQUIRED");
        }
        else if (strcmp(command.text, "ENABLE") == 0)
        {
            motor1_.enable();
            motor2_.enable();

            sendResponse("MOTORS ENABLED");
        }
        else
        {
            commandHandler_.processCommand(command.text);
        }
    }

    // ...i jedna, zawsze najnowsza pozycja tabletu.
    if (tabletCommands != nullptr &&
        xQueueReceive(tabletCommands, &command, 0) == pdTRUE)
    {
        if (started_ && !motionManager_.curveActive() && homingSequence_.isReady() && !gcodeProgram_.isRunning())
        {
            commandHandler_.processCommand(command.text);
        }
    }
    motionManager_.updateCurve();
}

void PlotterController::stop()
{
    curveValid_ = false;
    motionManager_.cancelCurve();
    gcodeProgram_.stop();
    motionManager_.clearLiveTarget();
    motionManager_.clearPreparedMotion();
    homingSequence_.abort();
    commandHandler_.processCommand("stop");
}

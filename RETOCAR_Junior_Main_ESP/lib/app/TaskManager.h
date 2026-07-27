#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include <Arduino.h>
#include "RobotMaster.h"

class TaskManager {
public:
    TaskManager(RobotMaster* robot);
    void begin();

private:
    RobotMaster* m_robot;

    static void Task_Control(void *pv);
    static void Task_Comm_Slave(void *pv);
    static void Task_Radio(void *pv);
    static void Task_System(void *pv);
};

#endif // TASK_MANAGER_H

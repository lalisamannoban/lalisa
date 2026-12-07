#ifndef SLAVE_APP_H
#define SLAVE_APP_H

void SlaveApp_Init(void);
void SlaveApp_LinkTask(void *argument);
void SlaveApp_YAxisTask(void *argument);
void SlaveApp_ZAxisTask(void *argument);
void SlaveApp_GripperTask(void *argument);

#endif

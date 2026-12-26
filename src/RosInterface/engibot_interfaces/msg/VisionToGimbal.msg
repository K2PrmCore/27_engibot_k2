uint8 mode                     #控制模式标志
float32 yaw                    #目标 Yaw 角度
float32 yaw_vel                #目标 Yaw 角速度 (前馈)
float32 yaw_acc                #目标 Yaw 角加速度 (前馈)
float32 pitch                  #目标 Pitch 角度
float32 pitch_vel              #目标 Pitch 角速度 (前馈)
float32 pitch_acc              #目标 Pitch 角加速度 (前馈)
uint32 timestamp               #目标状态生效时刻 (下位机时钟域, 0.01 ms, 偏移 27, 4 bytes)

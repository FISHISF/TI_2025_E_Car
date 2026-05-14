#include "attitude_algorithm.h"
#include <math.h>
#include "zf_device_imu660ra.h"
// #include "zf_device_imu660rb.h"
#include "zf_common_headfile.h"

// Inner func
void gyro_error_correct(Attitude_module* attitude_module) {
    attitude_module->attitude_data.gyro_x -= attitude_module->attitude_correct.drift_gyro_x;
    attitude_module->attitude_data.gyro_y -= attitude_module->attitude_correct.drift_gyro_y;
    attitude_module->attitude_data.gyro_z -= attitude_module->attitude_correct.drift_gyro_z;
    if (fabs(attitude_module->attitude_data.gyro_x) < attitude_module->attitude_correct.min_effective_gyro_x)
        attitude_module->attitude_data.gyro_x = 0.0f;
    if (fabs(attitude_module->attitude_data.gyro_y) < attitude_module->attitude_correct.min_effective_gyro_y)
        attitude_module->attitude_data.gyro_y = 0.0f;
    if (fabs(attitude_module->attitude_data.gyro_z) < attitude_module->attitude_correct.min_effective_gyro_z)
        attitude_module->attitude_data.gyro_z = 0.0f;
}

void get_acc(Attitude_module* attitude_module) {
    imu660ra_get_acc();
    attitude_module->attitude_data.acc_x = imu660ra_acc_transition(imu660ra_acc_x) * 980.0f;
    attitude_module->attitude_data.acc_y = imu660ra_acc_transition(imu660ra_acc_y) * 980.0f;
    attitude_module->attitude_data.acc_z = imu660ra_acc_transition(imu660ra_acc_z) * 980.0f;
    // imu660rb_get_acc();
    // attitude_module->attitude_data.acc_x = imu660rb_acc_transition(imu660rb_acc_x) * 980.0f;
    // attitude_module->attitude_data.acc_y = imu660rb_acc_transition(imu660rb_acc_y) * 980.0f;
    // attitude_module->attitude_data.acc_z = imu660rb_acc_transition(imu660rb_acc_z) * 980.0f;
}

void get_gyro(Attitude_module* attitude_module) {
    imu660ra_get_gyro();
    attitude_module->attitude_data.gyro_x = imu660ra_gyro_transition(imu660ra_gyro_x);
    attitude_module->attitude_data.gyro_y = imu660ra_gyro_transition(imu660ra_gyro_y);
    attitude_module->attitude_data.gyro_z = imu660ra_gyro_transition(imu660ra_gyro_z);
    // imu660rb_get_gyro();
    // attitude_module->attitude_data.gyro_x = imu660rb_gyro_transition(imu660rb_gyro_x);
    // attitude_module->attitude_data.gyro_y = imu660rb_gyro_transition(imu660rb_gyro_y);
    // attitude_module->attitude_data.gyro_z = imu660rb_gyro_transition(imu660rb_gyro_z);
    if (attitude_module->is_init) {
        gyro_error_correct(attitude_module);
    }
}

void calc_gyro_zero_drift(Attitude_module* attitude_module) {
    system_delay_ms(500);
    int cnt = 1000;
    for (int i = 0; i < cnt; i++) {
        get_gyro(attitude_module);
        attitude_module->attitude_correct.drift_gyro_x += attitude_module->attitude_data.gyro_x;
        attitude_module->attitude_correct.drift_gyro_y += attitude_module->attitude_data.gyro_y;
        attitude_module->attitude_correct.drift_gyro_z += attitude_module->attitude_data.gyro_z;
        system_delay_ms(2);
    }
    attitude_module->attitude_correct.drift_gyro_x /= (float)cnt;
    attitude_module->attitude_correct.drift_gyro_y /= (float)cnt;
    attitude_module->attitude_correct.drift_gyro_z /= (float)cnt;
}

// Outer Func

void init_attitude(Attitude_module* attitude_module, float sampling_period) {
    while (1)
    {
        if (imu660ra_init())
        {
            printf("\r\n imu660ra init error."); // imu660ra 初始化失败
        }
        else
        {
            printf("\r\n imu660ra init success."); // imu660ra 初始化成功
            break;
        }
    }
    // while (1)
    // {
    //     if (imu660rb_init())
    //     {
    //         printf("\r\n imu660rb init error."); // imu660rb 初始化失败
    //     }
    //     else
    //     {
    //         printf("\r\n imu660rb init success."); // imu660rb 初始化成功
    //         break;
    //     }
    // }
    attitude_module->is_init = false;

    initPose_Module(&(attitude_module->pose_module));

    attitude_module->pose_module.flag.run = true;
    attitude_module->pose_module.flag.use_mag = false;
    attitude_module->pose_module.interface.data.a_x = &(attitude_module->attitude_data.acc_x);
    attitude_module->pose_module.interface.data.a_y = &(attitude_module->attitude_data.acc_y);
    attitude_module->pose_module.interface.data.a_z = &(attitude_module->attitude_data.acc_z);
    attitude_module->pose_module.interface.data.g_x = &(attitude_module->attitude_data.gyro_x);
    attitude_module->pose_module.interface.data.g_y = &(attitude_module->attitude_data.gyro_y);
    attitude_module->pose_module.interface.data.g_z = &(attitude_module->attitude_data.gyro_z);

    attitude_module->attitude_data.acc_x = 0;
    attitude_module->attitude_data.acc_y = 0;
    attitude_module->attitude_data.acc_z = 0;
    attitude_module->attitude_data.gyro_x = 0;
    attitude_module->attitude_data.gyro_y = 0;
    attitude_module->attitude_data.gyro_z = 0;

    attitude_module->attitude_correct.drift_gyro_x = 0.0f;
    attitude_module->attitude_correct.drift_gyro_y = 0.0f;
    attitude_module->attitude_correct.drift_gyro_z = 0.0f;
    attitude_module->attitude_correct.min_effective_gyro_x = 0.3f;
    attitude_module->attitude_correct.min_effective_gyro_y = 0.3f;
    attitude_module->attitude_correct.min_effective_gyro_z = 0.3f;

    attitude_module->sampling_period = sampling_period;

    calc_gyro_zero_drift(attitude_module);

    attitude_module->is_init = true;
}

void update_attitude(Attitude_module* attitude_module) {
    get_acc(attitude_module);
    get_gyro(attitude_module);
    calculatePose_Module(&(attitude_module->pose_module), attitude_module->sampling_period);
}

Attitude_module attitude_module_instance;

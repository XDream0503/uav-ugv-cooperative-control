#include <assert.h>
#include <string.h>

#include "IMU.h"
#include "chassisAttitude.h"

int16_t imu660rb_gyro_x;
int16_t imu660rb_gyro_y;
int16_t imu660rb_gyro_z;
int16_t imu660rb_acc_x;
int16_t imu660rb_acc_y;
int16_t imu660rb_acc_z;

uint8_t imu660rb_init(void) { return 0u; }
void imu660rb_get_acc(void) {}
void imu660rb_get_gyro(void) {}
float imu660rb_acc_transition(int16_t value) { return (float) value; }
float imu660rb_gyro_transition(int16_t value) { return (float) value; }
void system_delay_ms(uint32_t ms) { (void) ms; }
uint8_t chassisAttitudeInit(chassisAttitudeStruct *attitude,
    float accX, float accY, float accZ)
{
    (void) attitude;
    (void) accX;
    (void) accY;
    (void) accZ;
    return 1u;
}
uint8_t chassisAttitudeUpdate(chassisAttitudeStruct *attitude,
    float gyroX, float gyroY, float gyroZ,
    float accX, float accY, float accZ, float dtS)
{
    (void) attitude;
    (void) gyroX;
    (void) gyroY;
    (void) gyroZ;
    (void) accX;
    (void) accY;
    (void) accZ;
    (void) dtS;
    return 1u;
}

void imuHostTestSetPublished(imuSnapshotStruct snapshot, uint32_t generation);

int main(void)
{
    imuSnapshotStruct published = {0};
    imuSnapshotStruct lastGood = {0};
    imuSnapshotStruct output;

    published.q0 = 1.0f;
    published.yawAngle = 0.75f;
    published.seq = 12u;
    published.fresh = 1u;
    published.healthy = 1u;
    published.valid = 1u;
    lastGood.q0 = 1.0f;
    lastGood.yawAngle = -0.25f;
    lastGood.seq = 11u;
    lastGood.fresh = 1u;
    lastGood.healthy = 1u;
    lastGood.valid = 1u;

    output = lastGood;
    imuHostTestSetPublished(published, 3u); /* writer置奇后被PIT抢占。 */
    assert(IMUTryGetSnapshot(&output) == 0u);
    assert(memcmp(&output, &lastGood, sizeof(output)) == 0);

    imuHostTestSetPublished(published, 4u);
    assert(IMUTryGetSnapshot(&output) == 1u);
    assert(memcmp(&output, &published, sizeof(output)) == 0);
    assert(IMUTryGetSnapshot(0) == 0u);
    return 0;
}

/* Gyroscope aim settings (P1-1).
 *
 * The old port's profile rows (PlayerProfile.GyroEnabled / GyroSensitivity
 * / GyroInvertYaw / GyroInvertPitch), as plain variables: the gyro code in
 * shim/src/platform_android.c reads them every pump, and the options-screen
 * rows that edit them are wired by a SEPARATE settings subagent -- this
 * header is only the shared declaration, so neither side has to touch the
 * other's files. Defaults match the old port: off, 0.5 sensitivity, no
 * inversions.
 *
 * AXIS SIGNS ARE A BEST GUESS FOR LANDSCAPE, MUST BE VERIFIED ON A REAL
 * DEVICE (the old source says so): yawDelta = -values[0]*dt and
 * pitchDelta = -values[1]*dt, integrated per sensor event. If a direction
 * feels backwards on device, flip the sign of that line only (or the
 * matching invert toggle). */
#ifndef GYRO_SETTINGS_H
#define GYRO_SETTINGS_H

extern int gyro_enabled;        /* 0 = off (default), 1 = on */
extern float gyro_sensitivity;  /* 0..1, like mouse sensitivity; default 0.5 */
extern int gyro_invert_yaw;     /* 0 = as calibrated, 1 = reversed */
extern int gyro_invert_pitch;   /* 0 = as calibrated, 1 = reversed */

#endif

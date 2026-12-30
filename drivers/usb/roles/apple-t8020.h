/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_T8020_H
#define _APPLE_T8020_H

struct device;
struct i2c_driver;
struct apple_camera;

extern struct i2c_driver apple_camera_i2c_driver;

struct apple_camera *apple_camera_get(struct device *dev);
const char *apple_camera_name(struct apple_camera *cam);
int apple_camera_status(struct apple_camera *cam);
int apple_camera_detect(struct apple_camera *cam, int status);
int apple_camera_route(struct apple_camera *cam);
int apple_camera_start(struct apple_camera *cam);
bool apple_camera_valid(struct apple_camera *cam);
void apple_camera_keepalive(struct apple_camera *cam);
int apple_camera_stop(struct apple_camera *cam);
int apple_camera_disconnect(struct apple_camera *cam);

#endif

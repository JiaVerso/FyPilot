/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-30 17:28:53
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-31 14:41:50
 * @FilePath: /FyPilot/applications/common/params/lib/param/mavlink_messages.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef MAVLINK_MESSAGES_H_
#define MAVLINK_MESSAGES_H_

#include <stdint.h>

#include "mavlink_stream.h"

/* Stream descriptor symbols implemented in streams/<NAME>.c */
extern const mavlink_stream_desc_t mavlink_stream_statustext_desc;
extern const mavlink_stream_desc_t mavlink_stream_command_long_desc;
extern const mavlink_stream_desc_t mavlink_stream_sys_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_battery_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_battery_info_desc;
extern const mavlink_stream_desc_t mavlink_stream_highres_imu_desc;
extern const mavlink_stream_desc_t mavlink_stream_scaled_imu_desc;
extern const mavlink_stream_desc_t mavlink_stream_scaled_imu2_desc;
extern const mavlink_stream_desc_t mavlink_stream_scaled_imu3_desc;
extern const mavlink_stream_desc_t mavlink_stream_scaled_pressure_desc;
extern const mavlink_stream_desc_t mavlink_stream_scaled_pressure2_desc;
extern const mavlink_stream_desc_t mavlink_stream_scaled_pressure3_desc;
extern const mavlink_stream_desc_t mavlink_stream_actuator_output_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_attitude_desc;
extern const mavlink_stream_desc_t mavlink_stream_attitude_quaternion_desc;
extern const mavlink_stream_desc_t mavlink_stream_vfr_hud_desc;
extern const mavlink_stream_desc_t mavlink_stream_gps_global_origin_desc;
extern const mavlink_stream_desc_t mavlink_stream_gps_raw_int_desc;
extern const mavlink_stream_desc_t mavlink_stream_gps2_raw_desc;
extern const mavlink_stream_desc_t mavlink_stream_system_time_desc;
extern const mavlink_stream_desc_t mavlink_stream_time_estimate_to_target_desc;
extern const mavlink_stream_desc_t mavlink_stream_timesync_desc;
extern const mavlink_stream_desc_t mavlink_stream_global_position_int_desc;
extern const mavlink_stream_desc_t mavlink_stream_landing_target_desc;
extern const mavlink_stream_desc_t mavlink_stream_local_position_ned_desc;
extern const mavlink_stream_desc_t mavlink_stream_mag_cal_report_desc;
extern const mavlink_stream_desc_t mavlink_stream_odometry_desc;
extern const mavlink_stream_desc_t mavlink_stream_estimator_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_estimator_sensor_fusion_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_vibration_desc;
extern const mavlink_stream_desc_t mavlink_stream_autopilot_state_for_gimbal_device_desc;
extern const mavlink_stream_desc_t mavlink_stream_gimbal_device_attitude_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_gimbal_manager_information_desc;
extern const mavlink_stream_desc_t mavlink_stream_gimbal_device_information_desc;
extern const mavlink_stream_desc_t mavlink_stream_gimbal_manager_set_pitchyaw_desc;
extern const mavlink_stream_desc_t mavlink_stream_gimbal_manager_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_gimbal_device_set_attitude_desc;
extern const mavlink_stream_desc_t mavlink_stream_home_position_desc;
extern const mavlink_stream_desc_t mavlink_stream_hygrometer_sensor_desc;
extern const mavlink_stream_desc_t mavlink_stream_servo_output_raw_0_desc;
extern const mavlink_stream_desc_t mavlink_stream_servo_output_raw_1_desc;
extern const mavlink_stream_desc_t mavlink_stream_hil_actuator_controls_desc;
extern const mavlink_stream_desc_t mavlink_stream_position_target_global_int_desc;
extern const mavlink_stream_desc_t mavlink_stream_position_target_local_ned_desc;
extern const mavlink_stream_desc_t mavlink_stream_attitude_target_desc;
extern const mavlink_stream_desc_t mavlink_stream_rc_channels_desc;
extern const mavlink_stream_desc_t mavlink_stream_manual_control_desc;
extern const mavlink_stream_desc_t mavlink_stream_manual_input_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_optical_flow_rad_desc;
extern const mavlink_stream_desc_t mavlink_stream_named_value_float_desc;
extern const mavlink_stream_desc_t mavlink_stream_debug_desc;
extern const mavlink_stream_desc_t mavlink_stream_debug_vect_desc;
extern const mavlink_stream_desc_t mavlink_stream_debug_float_array_desc;
extern const mavlink_stream_desc_t mavlink_stream_nav_controller_output_desc;
extern const mavlink_stream_desc_t mavlink_stream_camera_trigger_desc;
extern const mavlink_stream_desc_t mavlink_stream_camera_image_captured_desc;
extern const mavlink_stream_desc_t mavlink_stream_distance_sensor_desc;
extern const mavlink_stream_desc_t mavlink_stream_extended_sys_state_desc;
extern const mavlink_stream_desc_t mavlink_stream_altitude_desc;
extern const mavlink_stream_desc_t mavlink_stream_adsb_vehicle_desc;
extern const mavlink_stream_desc_t mavlink_stream_collision_desc;
extern const mavlink_stream_desc_t mavlink_stream_wind_cov_desc;
extern const mavlink_stream_desc_t mavlink_stream_mount_orientation_desc;
extern const mavlink_stream_desc_t mavlink_stream_high_latency2_desc;
extern const mavlink_stream_desc_t mavlink_stream_hil_state_quaternion_desc;
extern const mavlink_stream_desc_t mavlink_stream_ping_desc;
extern const mavlink_stream_desc_t mavlink_stream_orbit_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_figure_eight_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_obstacle_distance_desc;
extern const mavlink_stream_desc_t mavlink_stream_open_drone_id_basic_id_desc;
extern const mavlink_stream_desc_t mavlink_stream_open_drone_id_location_desc;
extern const mavlink_stream_desc_t mavlink_stream_open_drone_id_system_desc;
extern const mavlink_stream_desc_t mavlink_stream_open_drone_id_arm_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_esc_info_desc;
extern const mavlink_stream_desc_t mavlink_stream_esc_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_esc_eeprom_desc;
extern const mavlink_stream_desc_t mavlink_stream_autopilot_version_desc;
extern const mavlink_stream_desc_t mavlink_stream_protocol_version_desc;
extern const mavlink_stream_desc_t mavlink_stream_flight_information_desc;
extern const mavlink_stream_desc_t mavlink_stream_fuel_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_gps_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_storage_information_desc;
extern const mavlink_stream_desc_t mavlink_stream_component_information_desc;
extern const mavlink_stream_desc_t mavlink_stream_component_metadata_desc;
extern const mavlink_stream_desc_t mavlink_stream_raw_rpm_desc;
extern const mavlink_stream_desc_t mavlink_stream_efi_status_desc;
extern const mavlink_stream_desc_t mavlink_stream_uavionix_adsb_out_cfg_desc;
extern const mavlink_stream_desc_t mavlink_stream_uavionix_adsb_out_dynamic_desc;
extern const mavlink_stream_desc_t mavlink_stream_gnss_integrity_desc;
extern const mavlink_stream_desc_t mavlink_stream_available_modes_desc;
extern const mavlink_stream_desc_t mavlink_stream_current_mode_desc;
extern const mavlink_stream_desc_t mavlink_stream_global_position_sensor_desc;
extern const mavlink_stream_desc_t mavlink_stream_wheel_distance_desc;

/* vtable */
typedef struct mavlink_stream_ops 
{
	bool (*const_rate)(void);
	uint32_t (*get_size)(mavlink_stream_t *stream);
	uint32_t (*get_size_avg)(mavlink_stream_t *stream);
	bool (*send)(mavlink_stream_t *stream);
	void (*update_data)(mavlink_stream_t *stream);
	bool (*request_message)(mavlink_stream_t *stream, float value);
	void (*destroy)(mavlink_stream_t *stream);
} mavlink_stream_ops_t;

/* Stream descriptor */
typedef struct mavlink_stream_desc {
	mavlink_stream_t *(instance)(struct mavlink *mavlink);
	const char *name;
	uint16_t id;
} mavlink_stream_desc_t;

const char *get_stream_name(uint16_t msg_id);

/*
 * C does not support function overloading, so the two C++ overloads
 *   create_mavlink_stream(const char *stream_name, Mavlink *mavlink)
 *   create_mavlink_stream(uint16_t msg_id, Mavlink *mavlink)
 * become two differently named functions here.
 */
mavlink_stream_t *create_mavlink_stream_by_name(const char *stream_name, struct mavlink *mavlink);
mavlink_stream_t *create_mavlink_stream_by_id(uint16_t msg_id, struct mavlink *mavlink);



#endif /* MAVLINK_MESSAGES_H_ */

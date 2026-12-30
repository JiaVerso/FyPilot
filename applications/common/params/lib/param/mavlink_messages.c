#include "streams/HEARTBEAT.h"

#if defined FULL_MESSAGE_TRANSFER
#include "streams/GLOBAL_POSITION_INT.h"
#include "streams/GPS_GLOBAL_ORIGIN.h"
#include "streams/GPS_RAW_INT.h"
#include "streams/GPS_STATUS.h"
#include "streams/HIGHRES_IMU.h"
#include "streams/HIL_ACTUATOR_CONTROLS.h"
#include "streams/HIL_STATE_QUATERNION.h"
#include "streams/HOME_POSITION.h"
#include "streams/HYGROMETER_SENSOR.h"
#include "streams/LANDING_TARGET.h"
#include "streams/LOCAL_POSITION_NED.h"

#include "streams/MANUAL_CONTROL.h"
#include "streams/MOUNT_ORIENTATION.h"
#include "streams/NAV_CONTROLLER_OUTPUT.h"
#include "streams/OBSTACLE_DISTANCE.h"
#include "streams/OPEN_DRONE_ID_BASIC_ID.h"
#include "streams/OPEN_DRONE_ID_LOCATION.h"
#include "streams/OPEN_DRONE_ID_SYSTEM.h"
#include "streams/OPEN_DRONE_ID_ARM_STATUS.h"
#include "streams/OPTICAL_FLOW_RAD.h"
#include "streams/ORBIT_EXECUTION_STATUS.h"
#include "streams/PING.h"
#include "streams/POSITION_TARGET_GLOBAL_INT.h"
#include "streams/POSITION_TARGET_LOCAL_NED.h"
#include "streams/PROTOCOL_VERSION.h"
#include "streams/RAW_RPM.h"
#include "streams/RC_CHANNELS.h"
#include "streams/SCALED_IMU.h"
#include "streams/SCALED_IMU2.h"
#include "streams/SCALED_IMU3.h"
#include "streams/SCALED_PRESSURE.h"
#include "streams/SERVO_OUTPUT_RAW.h"
#include "streams/STATUSTEXT.h"
#include "streams/STORAGE_INFORMATION.h"
#include "streams/SYS_STATUS.h"
#include "streams/SYSTEM_TIME.h"
#endif

/* Stream descriptor symbols implemented in streams/<NAME>.c */
extern const mavlink_stream_desc_t mavlink_stream_heartbeat_desc;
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

/* Equivalent of C++ constexpr StreamListItem streams_list[] */
static const mavlink_stream_desc_t* streams_list[] = {
#if defined(HEARTBEAT_HPP)
	&mavlink_stream_heartbeat_desc,
#endif // HEARTBEAT_HPP
#if defined(STATUSTEXT_HPP)
	&mavlink_stream_statustext_desc,
#endif // STATUSTEXT_HPP
#if defined(COMMAND_LONG_HPP)
	&mavlink_stream_command_long_desc,
#endif // COMMAND_LONG_HPP
#if defined(SYS_STATUS_HPP)
	&mavlink_stream_sys_status_desc,
#endif // SYS_STATUS_HPP
	&mavlink_stream_battery_status_desc,
#if defined(BATTERY_INFO_HPP)
	&mavlink_stream_battery_info_desc,
#endif // BATTERY_INFO_HPP
#if defined(HIGHRES_IMU_HPP)
	&mavlink_stream_highres_imu_desc,
#endif // HIGHRES_IMU_HPP
#if defined(SCALED_IMU_HPP)
	&mavlink_stream_scaled_imu_desc,
#endif // SCALED_IMU_HPP
#if defined(SCALED_IMU2_HPP)
	&mavlink_stream_scaled_imu2_desc,
#endif // SCALED_IMU2_HPP
#if defined(SCALED_IMU3_HPP)
	&mavlink_stream_scaled_imu3_desc,
#endif // SCALED_IMU3_HPP
#if defined(SCALED_PRESSURE_HPP)
	&mavlink_stream_scaled_pressure_desc,
#endif // SCALED_PRESSURE
#if defined(SCALED_PRESSURE2_HPP)
	&mavlink_stream_scaled_pressure2_desc,
#endif // SCALED_PRESSURE2
#if defined(SCALED_PRESSURE3_HPP)
	&mavlink_stream_scaled_pressure3_desc,
#endif // SCALED_PRESSURE3
#if defined(ACTUATOR_OUTPUT_STATUS_HPP)
	&mavlink_stream_actuator_output_status_desc,
#endif // ACTUATOR_OUTPUT_STATUS_HPP
#if defined(ATTITUDE_HPP)
	&mavlink_stream_attitude_desc,
#endif // ATTITUDE_HPP
#if defined(ATTITUDE_QUATERNION_HPP)
	&mavlink_stream_attitude_quaternion_desc,
#endif // ATTITUDE_QUATERNION_HPP
#if defined(VFR_HUD_HPP)
	&mavlink_stream_vfr_hud_desc,
#endif // VFR_HUD_HPP
#if defined(GPS_GLOBAL_ORIGIN_HPP)
	&mavlink_stream_gps_global_origin_desc,
#endif // GPS_GLOBAL_ORIGIN_HPP
#if defined(GPS_RAW_INT_HPP)
	&mavlink_stream_gps_raw_int_desc,
#endif // GPS_RAW_INT_HPP
#if defined(GPS2_RAW_HPP)
	&mavlink_stream_gps2_raw_desc,
#endif // GPS2_RAW_HPP
#if defined(SYSTEM_TIME_HPP)
	&mavlink_stream_system_time_desc,
#endif // SYSTEM_TIME_HPP
#if defined(TIME_ESTIMATE_TO_TARGET_HPP)
	&mavlink_stream_time_estimate_to_target_desc,
#endif // TIME_ESTIMATE_TO_TARGET_HPP
#if defined(TIMESYNC_HPP)
	&mavlink_stream_timesync_desc,
#endif // TIMESYNC_HPP
#if defined(GLOBAL_POSITION_INT_HPP)
	&mavlink_stream_global_position_int_desc,
#endif // GLOBAL_POSITION_INT_HPP
#if defined(LANDING_TARGET_HPP)
	&mavlink_stream_landing_target_desc,
#endif
#if defined(LOCAL_POSITION_NED_HPP)
	&mavlink_stream_local_position_ned_desc,
#endif // LOCAL_POSITION_NED_HPP
#if defined(MAG_CAL_REPORT_HPP)
	&mavlink_stream_mag_cal_report_desc,
#endif // MAG_CAL_REPORT_HPP
#if defined(ODOMETRY_HPP)
	&mavlink_stream_odometry_desc,
#endif // ODOMETRY_HPP
#if defined(ESTIMATOR_STATUS_HPP)
	&mavlink_stream_estimator_status_desc,
#endif // ESTIMATOR_STATUS_HPP
#if defined(ESTIMATOR_SENSOR_FUSION_STATUS_HPP)
	&mavlink_stream_estimator_sensor_fusion_status_desc,
#endif // ESTIMATOR_SENSOR_FUSION_STATUS_HPP
#if defined(VIBRATION_HPP)
	&mavlink_stream_vibration_desc,
#endif // VIBRATION_HPP
#if defined(AUTOPILOT_STATE_FOR_GIMBAL_DEVICE_HPP)
	&mavlink_stream_autopilot_state_for_gimbal_device_desc,
#endif // AUTOPILOT_STATE_FOR_GIMBAL_DEVICE_HPP
#if defined(GIMBAL_DEVICE_ATTITUDE_STATUS_HPP)
	&mavlink_stream_gimbal_device_attitude_status_desc,
#endif // GIMBAL_DEVICE_ATTITUDE_STATUS_HPP
#if defined(GIMBAL_MANAGER_INFORMATION_HPP)
	&mavlink_stream_gimbal_manager_information_desc,
#endif // GIMBAL_MANAGER_INFORMATION_HPP
#if defined(GIMBAL_DEVICE_INFORMATION_HPP)
	&mavlink_stream_gimbal_device_information_desc,
#endif // GIMBAL_DEVICE_INFORMATION_HPP
#if defined(GIMBAL_MANAGER_SET_PITCHYAW_HPP)
	&mavlink_stream_gimbal_manager_set_pitchyaw_desc,
#endif // GIMBAL_MANAGER_SET_PITCHYAW_HPP
#if defined(GIMBAL_MANAGER_STATUS_HPP)
	&mavlink_stream_gimbal_manager_status_desc,
#endif // GIMBAL_MANAGER_STATUS_HPP
#if defined(GIMBAL_DEVICE_SET_ATTITUDE_HPP)
	&mavlink_stream_gimbal_device_set_attitude_desc,
#endif // GIMBAL_DEVICE_SET_ATTITUDE_HPP
#if defined(HOME_POSITION_HPP)
	&mavlink_stream_home_position_desc,
#endif // HOME_POSITION_HPP
#if defined(HYGROMETER_SENSOR_HPP)
	&mavlink_stream_hygrometer_sensor_desc,
#endif // HYGROMETER_SENSOR_HPP
#if defined(SERVO_OUTPUT_RAW_HPP)
	&mavlink_stream_servo_output_raw_0_desc,
	&mavlink_stream_servo_output_raw_1_desc,
#endif // SERVO_OUTPUT_RAW_HPP
#if defined(HIL_ACTUATOR_CONTROLS_HPP)
	&mavlink_stream_hil_actuator_controls_desc,
#endif // HIL_ACTUATOR_CONTROLS_HPP
#if defined(POSITION_TARGET_GLOBAL_INT_HPP)
	&mavlink_stream_position_target_global_int_desc,
#endif // POSITION_TARGET_GLOBAL_INT_HPP
#if defined(POSITION_TARGET_LOCAL_NED_HPP)
	&mavlink_stream_position_target_local_ned_desc,
#endif // POSITION_TARGET_LOCAL_NED_HPP
#if defined(ATTITUDE_TARGET_HPP)
	&mavlink_stream_attitude_target_desc,
#endif // ATTITUDE_TARGET_HPP
#if defined(RC_CHANNELS_HPP)
	&mavlink_stream_rc_channels_desc,
#endif // RC_CHANNELS_HPP
#if defined(MANUAL_CONTROL_HPP)
	&mavlink_stream_manual_control_desc,
#endif // MANUAL_CONTROL_HPP
#if defined(MANUAL_INPUT_STATUS_HPP)
	&mavlink_stream_manual_input_status_desc,
#endif // MANUAL_INPUT_STATUS_HPP
#if defined(OPTICAL_FLOW_RAD_HPP)
	&mavlink_stream_optical_flow_rad_desc,
#endif // OPTICAL_FLOW_RAD_HPP
#if defined(NAMED_VALUE_FLOAT_HPP)
	&mavlink_stream_named_value_float_desc,
#endif // NAMED_VALUE_FLOAT_HPP
#if defined(DEBUG_HPP)
	&mavlink_stream_debug_desc,
#endif // DEBUG_HPP
#if defined(DEBUG_VECT_HPP)
	&mavlink_stream_debug_vect_desc,
#endif // DEBUG_VECT_HPP
#if defined(DEBUG_FLOAT_ARRAY_HPP)
	&mavlink_stream_debug_float_array_desc,
#endif // DEBUG_FLOAT_ARRAY_HPP
#if defined(NAV_CONTROLLER_OUTPUT_HPP)
	&mavlink_stream_nav_controller_output_desc,
#endif // NAV_CONTROLLER_OUTPUT_HPP
#if defined(CAMERA_TRIGGER_HPP)
	&mavlink_stream_camera_trigger_desc,
#endif // CAMERA_TRIGGER_HPP
#if defined(CAMERA_IMAGE_CAPTURED_HPP)
	&mavlink_stream_camera_image_captured_desc,
#endif // CAMERA_IMAGE_CAPTURED_HPP
#if defined(DISTANCE_SENSOR_HPP)
	&mavlink_stream_distance_sensor_desc,
#endif // DISTANCE_SENSOR_HPP
#if defined(EXTENDED_SYS_STATE_HPP)
	&mavlink_stream_extended_sys_state_desc,
#endif // EXTENDED_SYS_STATE_HPP
#if defined(ALTITUDE_HPP)
	&mavlink_stream_altitude_desc,
#endif // ALTITUDE_HPP
#if defined(ADSB_VEHICLE_HPP)
	&mavlink_stream_adsb_vehicle_desc,
#endif // ADSB_VEHICLE_HPP
#if defined(COLLISION_HPP)
	&mavlink_stream_collision_desc,
#endif // COLLISION_HPP
#if defined(WIND_COV_HPP)
	&mavlink_stream_wind_cov_desc,
#endif // WIND_COV_HPP
#if defined(MOUNT_ORIENTATION_HPP)
	&mavlink_stream_mount_orientation_desc,
#endif // MOUNT_ORIENTATION_HPP
#if defined(HIGH_LATENCY2_HPP)
	&mavlink_stream_high_latency2_desc,
#endif // HIGH_LATENCY2_HPP
#if defined(HIL_STATE_QUATERNION_HPP)
	&mavlink_stream_hil_state_quaternion_desc,
#endif // HIL_STATE_QUATERNION_HPP
#if defined(PING_HPP)
	&mavlink_stream_ping_desc,
#endif // PING_HPP
#if defined(ORBIT_EXECUTION_STATUS_HPP)
	&mavlink_stream_orbit_status_desc,
#endif // ORBIT_EXECUTION_STATUS_HPP
#if defined(FIGURE_EIGHT_EXECUTION_STATUS_HPP)
	&mavlink_stream_figure_eight_status_desc,
#endif // FIGURE_EIGHT_EXECUTION_STATUS_HPP
#if defined(OBSTACLE_DISTANCE_HPP)
	&mavlink_stream_obstacle_distance_desc,
#endif // OBSTACLE_DISTANCE_HPP
#if defined(OPEN_DRONE_ID_BASIC_ID_HPP)
	&mavlink_stream_open_drone_id_basic_id_desc,
#endif // OPEN_DRONE_ID_BASIC_ID_HPP
#if defined(OPEN_DRONE_ID_LOCATION_HPP)
	&mavlink_stream_open_drone_id_location_desc,
#endif // OPEN_DRONE_ID_LOCATION_HPP
#if defined(OPEN_DRONE_ID_SYSTEM_HPP)
	&mavlink_stream_open_drone_id_system_desc,
#endif // OPEN_DRONE_ID_SYSTEM_HPP
#if defined(OPEN_DRONE_ID_ARM_STATUS_HPP)
	&mavlink_stream_open_drone_id_arm_status_desc,
#endif // OPEN_DRONE_ID_ARM_STATUS_HPP
#if defined(ESC_INFO_HPP)
	&mavlink_stream_esc_info_desc,
#endif // ESC_INFO_HPP
#if defined(ESC_STATUS_HPP)
	&mavlink_stream_esc_status_desc,
#endif // ESC_STATUS_HPP
#if defined(ESC_EEPROM_HPP)
	&mavlink_stream_esc_eeprom_desc,
#endif // ESC_EEPROM_HPP
#if defined(AUTOPILOT_VERSION_HPP)
	&mavlink_stream_autopilot_version_desc,
#endif // AUTOPILOT_VERSION_HPP
#if defined(PROTOCOL_VERSION_HPP)
	&mavlink_stream_protocol_version_desc,
#endif // PROTOCOL_VERSION_HPP
#if defined(FLIGHT_INFORMATION_HPP)
	&mavlink_stream_flight_information_desc,
#endif // FLIGHT_INFORMATION_HPP
#if defined(FUEL_STATUS_HPP)
	&mavlink_stream_fuel_status_desc,
#endif // FUEL_STATUS_HPP
#if defined(GPS_STATUS_HPP)
	&mavlink_stream_gps_status_desc,
#endif // GPS_STATUS_HPP
#if defined(STORAGE_INFORMATION_HPP)
	&mavlink_stream_storage_information_desc,
#endif // STORAGE_INFORMATION_HPP
#if defined(COMPONENT_INFORMATION_HPP)
	&mavlink_stream_component_information_desc,
#endif // COMPONENT_INFORMATION_HPP
#if defined(COMPONENT_METADATA_HPP)
	&mavlink_stream_component_metadata_desc,
#endif // COMPONENT_METADATA_HPP
#if defined(RAW_RPM_HPP)
	&mavlink_stream_raw_rpm_desc,
#endif // RAW_RPM_HPP
#if defined(EFI_STATUS_HPP)
	&mavlink_stream_efi_status_desc,
#endif // EFI_STATUS_HPP
#if defined(UAVIONIX_ADSB_OUT_CFG_HPP)
	&mavlink_stream_uavionix_adsb_out_cfg_desc,
#endif // UAVIONIX_ADSB_OUT_CFG_HPP
#if defined(UAVIONIX_ADSB_OUT_DYNAMIC_HPP)
	&mavlink_stream_uavionix_adsb_out_dynamic_desc,
#endif // UAVIONIX_ADSB_OUT_DYNAMIC_HPP
#if defined(GNSS_INTEGRITY_HPP)
	&mavlink_stream_gnss_integrity_desc,
#endif // GNSS_INTEGRITY_HPP
#if defined(AVAILABLE_MODES_HPP)
	&mavlink_stream_available_modes_desc,
#endif // AVAILABLE_MODES_HPP
#if defined(CURRENT_MODE_HPP)
	&mavlink_stream_current_mode_desc,
#endif // CURRENT_MODE_HPP
#if defined(GLOBAL_POSITION_SENSOR_HPP)
	&mavlink_stream_global_position_sensor_desc,
#endif // GLOBAL_POSITION_SENSOR_HPP
#if defined(WHEEL_DISTANCE_HPP)
	&mavlink_stream_wheel_distance_desc,
#endif // WHEEL_DISTANCE_HPP
#define MAVLINK_EXTENSION_STREAM_ITEM(stream, index) &stream##_desc,
	MAVLINK_EXTENSION_STREAMS(MAVLINK_EXTENSION_STREAM_ITEM)
#undef MAVLINK_EXTENSION_STREAM_ITEM

};

#define STREAMS_LIST_COUNT (sizeof(streams_list) / sizeof(streams_list[0]))

const char *get_stream_name(const uint16_t msg_id)
{
	/* search for stream with specified msg id in supported streams list */
	for (size_t i = 0; i < STREAMS_LIST_COUNT; i++) {
		const mavlink_stream_desc_t *stream = streams_list[i];

		if (msg_id == stream->id) {
			return stream->name;
		}
	}

	return NULL;
}

mavlink_stream_t *create_mavlink_stream_by_name(const char *stream_name, struct mavlink *mavlink)
{
	/* search for stream with specified name in supported streams list */
	if (stream_name != NULL) {
		for (size_t i = 0; i < STREAMS_LIST_COUNT; i++) {
			const mavlink_stream_desc_t *stream = streams_list[i];

			if (strcmp(stream_name, stream->name) == 0) {
				return stream->new_instance(mavlink);
			}
		}
	}

	return NULL;
}

mavlink_stream_t *create_mavlink_stream_by_id(const uint16_t msg_id, struct mavlink *mavlink)
{
	/* search for stream with specified msg id in supported streams list */
	for (size_t i = 0; i < STREAMS_LIST_COUNT; i++) {
		const mavlink_stream_desc_t *stream = streams_list[i];

		if (msg_id == stream->id) {
			return stream->new_instance(mavlink);
		}
	}

	return NULL;
}
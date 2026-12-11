#!/usr/bin/env bash

source $HUSKY_SETUP_SCRIPT_PATH/log_utils.sh

## Serial port of a USB adapter, from its stable /dev/serial/by-id name.
# A missing adapter is never replaced by another tty: that would make a driver
# open (and reconfigure) another device's port, e.g. the base MCU's. The
# variable then holds the by-id path itself, so the driver fails on it and the
# error names the missing device.
function _husky_serial_port() {  # <variable> <device> <by-id path>
	local port
	port=$(readlink -e "$3")
	if [ -z "$port" ]; then
		print_warn "$2 serial adapter not found: $3"
		port=$3
	fi
	export "$1=$port"
}

## Get IP in eno1 adapter (cisco router)
function _husky_get_ip() {
	## Setup base (wheel...) serial port
	_husky_serial_port HUSKY_PORT "Husky base (MCU)" /dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller_D-if00-port0


	## Setup OBC own IP
	export OWN_IP=$(ifconfig eno1 | sed -En 's/127.0.0.1//;s/.*inet (addr:)?(([0-9]*\.){3}[0-9]*).*/\2/p')
	if [ -z "$OWN_IP"  ]
	then
		export OWN_IP=127.0.0.1
	fi
}

## Get ttyUSB port in which IMU is connected
function _husky_get_imu_port() {
	_husky_serial_port IMU_PORT "UM7 IMU" /dev/serial/by-id/usb-FTDI_TTL232R-3V3_FTCEUT0Q-if00-port0
}

function _husky_get_dht22_port() {
	_husky_serial_port DHT22_PORT "DHT22 (ESP8266)" /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
}

## IP and port configuration
function _husky_export_ip() {
	_husky_get_ip
	_husky_get_imu_port
	_husky_get_dht22_port
	_husky_setup_urdf
	export HUSKY_OBC_IP=$OWN_IP 					# Husky on board computer IP 
	# export HUSKY_LIDAR_IP=$(getent hosts os-122512000307.local | awk '{print $1}') 			# LIDAR HOSTNAME NEW
	# export HUSKY_LIDAR_IP=$(getent hosts os-122138000706.local | awk '{print $1}') 			# LIDAR IP ORIGINAL
	export HUSKY_LIDAR_IP=169.254.252.240 			# LIDAR IP ORIGINAL
	export HUSKY_LIDAR_IP_DEST=$(ip addr show enp2s0 | grep "inet " | awk '{print $2}' | cut -d/ -f1)
	# export HUSKY_LIDAR_IP_DEST=169.254.97.224 
	export HUSKY_GPS_PORT="/dev/ttyS0"			# GPS serial port
	export HUSKY_IMU_PORT=$IMU_PORT				# IMU serial port
	
	export FRONTAL_FISHEYE_IP="192.168.4.7"
    export REAR_FISHEYE_IP="192.168.4.8"
	export MULTISPECTRAL_VISIBLE_IP="192.168.4.5"
	export MULTISPECTRAL_LWIR_IP="192.168.4.6"
	
	export HUSKY_WIFI_IP=192.168.1.151 # Static IP configured 
	# export HUSKY_WIFI_IP=$(ip addr show wlp3s0 | grep "inet " | awk '{print $2}' | cut -d/ -f1)

}


## Parameters that Clearpath's husky_control loads last (control.launch reads HUSKY_CONFIG_EXTRAS): husky_manager's
# twist_mux inputs, with the autonomy's nav/cmd_vel. Without that file (an older husky_manager) the variable is not
# set and husky_base starts with Clearpath's inputs only.
function _husky_control_extras() {
	local extras=/home/administrator/husky_noetic_ws/src/husky_manager/config/husky_control_extras.yaml
	if [ -f "$extras" ]; then
		export HUSKY_CONFIG_EXTRAS=$extras
	else
		print_warn "$extras not found: twist_mux without the autonomy input nav/cmd_vel"
	fi
}


## Check if setup was already sourced and env vars are loaded. If not, load them.
function _husky_check_setup() {
	if [[ $ROS_CONFIGURED -eq 0 ]]
	then
		husky_ros_setup
	else
		print_info "ROS ws was already configured, not resourcing it."
	fi
}

## Report the PTP state (changes nothing): the ptp_phc2sys and ptp_cameras_lidar
# units, the clock state when PTP started and the Ouster's PTP state and offset.
function _husky_ptp_status() {
	local s
	for s in ptp_phc2sys ptp_cameras_lidar; do
		if systemctl is-active -q $s; then
			print_green "$s.service active"
		else
			print_warn "$s.service NOT active: run 'sudo systemctl restart ptp_phc2sys ptp_cameras_lidar'"
		fi
	done
	[[ -f /run/husky_time_state ]] && print_info "Clock state at PTP start: $(cat /run/husky_time_state)"
	local state off
	read -r state off < <(curl -s -m 2 "http://${HUSKY_LIDAR_IP:-169.254.252.240}/api/v1/time/ptp" 2>/dev/null | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin); print(d["port_data_set"]["port_state"], int(d["current_data_set"]["offset_from_master"]))
except Exception: print("unreachable", 0)')
	if [[ "$state" == unreachable ]]; then
		print_warn "Ouster PTP state not reachable"
	elif [[ "$state" != SLAVE ]]; then
		print_warn "Ouster PTP port state: $state (not locked)"
	elif (( ${off#-} < 1000000 )); then
		print_green "Ouster PTP port state: SLAVE (locked to grandmaster, offset $off ns)"
	else
		print_warn "Ouster PTP port state: SLAVE but $off ns from the grandmaster (ouster_ptp_guard resyncs it if over 1 s)"
	fi
}

## Configure extras for URDF of base husky
function _husky_setup_urdf() {
	## Disable default EKF as it will be loaded later including Ouster IMU
	export ENABLE_EKF=false

	## Configure file with extras to be included in URDF
	export HUSKY_URDF_EXTRAS="$HUSKY_SETUP_SCRIPT_PATH/../urdf/husky_extras.urdf.xacro"
	
	## Export IMU setup
	um7_imu_enclosure_x_size=0.028
	um7_imu_enclosure_y_size=0.028
	um7_imu_enclosure_z_size=0.009
	
	# export HUSKY_IMU_XYZ="$(echo "0.291+$um7_imu_enclosure_x_size*0.5" | bc) 0 $(echo "0.284-$um7_imu_enclosure_z_size*0.5" | bc)" 
	export HUSKY_IMU_XYZ=" -0.035 0.0 $(echo "0.022+$um7_imu_enclosure_z_size*0.5"| bc)"
	export HUSKY_IMU_RPY="0 0 0"
	export HUSKY_IMU_PARENT="top_plate_link"
		
	#export HUSKY_LIDAR_XYZ="$(echo "0.291+$um7_imu_enclosure_x_size*0.5" | bc) 0 0.361925"
	export HUSKY_LIDAR_XYZ="-0.075 0 0.58" 
	export HUSKY_LIDAR_RPY="0 0 0"
	
}


# function _husky_flir_setup()
# {
# 	# CHECK_FILE="/tmp/.husky_flir_configured_true.check"
# 	# if [[ -f $CHECK_FILE ]]
# 	# then
# 	# 	print_green "FLIR camera was already synced."
# 	# else
# 	# 	echo "Clearing previous XML cahce  data from A68 camera"
# 	# 	rm ~/.config/spinnaker/xml/A68_M0000726_GenICam.xml
# 	# 	print_green "Configuring FLIR camera to have correct IP."
# 	# 	# Strange IP appears in paralel in enp1s0 to the Static one configured...
# 	# 	# Good bye to it :)
# 	# 	# (cd  /opt/spinnaker/bin && ./GigEConfig -a)
# 	# 	# (cd  /opt/spinnaker/bin && ./GigEConfig -s M0000726 -i 192.168.4.6 -n 255.255.255.0 -g 192.168.4.2)
# 	# 	touch $CHECK_FILE
# 	# fi
# }


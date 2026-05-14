#!/bin/bash
echo "EMERGENCY STOP"
MAV="http://localhost/mavlink2rest/v1/mavlink"
curl -s -X POST -H "Content-Type: application/json" -d '{"header":{"system_id":255,"component_id":240,"sequence":0},"message":{"type":"COMMAND_LONG","target_system":1,"target_component":1,"command":{"type":"MAV_CMD_DO_SET_MODE"},"confirmation":0,"param1":1,"param2":4,"param3":0,"param4":0,"param5":0,"param6":0,"param7":0}}' "$MAV" > /dev/null 2>&1
curl -s -X POST -H "Content-Type: application/json" -d '{"header":{"system_id":255,"component_id":240,"sequence":0},"message":{"type":"COMMAND_LONG","target_system":1,"target_component":1,"command":{"type":"MAV_CMD_COMPONENT_ARM_DISARM"},"confirmation":0,"param1":0,"param2":21196,"param3":0,"param4":0,"param5":0,"param6":0,"param7":0}}' "$MAV" > /dev/null 2>&1
pkill -f fusion_engine.py 2>/dev/null || true
pkill -f nav_controller.py 2>/dev/null || true
echo "STOPPED"

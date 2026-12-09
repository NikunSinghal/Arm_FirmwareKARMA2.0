# arm_firmware

## USB Commands

```

PING

```
```

SET_POS <id> <angle_deg>
GET_POS <id>

```
```

SET_SPEED <id> <percent>
SET_SPEED_RPM <id> <rpm>
GET_SPEED <id>

```
```

GET_TORQUE <id>

```
```

GET_BAUD

```
```

GET_ID
GET_ID_AND_BAUD
CHANGE_ID <id> <new_id>
CHANGE_ID <new_id>
SET_ID <id> <new_id>
SET_ID <new_id>
FULL_RESET <id> <new_id>
FACTORY_RESET <id> <new_id>
RESET <id> <new_id>

```
```

GRIPPER <0/1>
GRIPPER <id> <0/1>

```
* `0`: Open gripper to `GRIPPER_MAX_OPEN_ANGLE`.
* `1`: Close gripper until present load crosses `GRIPPER_LOAD_THRESHOLD` (keep it 20 for now), then stops and maintains that position.

### Responses
```

OK
ERR CMD
ERR ID
ERR ARG
ERR RANGE <number>

```

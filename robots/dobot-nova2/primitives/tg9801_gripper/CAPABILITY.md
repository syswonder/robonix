# TG-9801

Use official gripper/info, gripper/open and gripper/grip. Query info before assuming support. Set relative_speed=0, relative_effort=0, expected_object_width_valid=false and expected_object_width_m=0 for configured adaptive defaults. Non-default relative settings and expected-width criteria are not declared for this device.

Dispatch success is not completion. Poll gripper/get_state or tg9801/get_state for measured motion/contact. Unknown opening width and force ranges remain invalid. Raw position is not metres; force percentage is not measured newtons. No jaw stop or calibrated width move is declared. This package never moves the arm.

A separate closed-loop task should own arm/tool sequencing. Do not concurrently issue manual jaw commands and a running grasp task. A release can end a hold; an arm stop does not halt the jaws.

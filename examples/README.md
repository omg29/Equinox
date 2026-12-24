# Examples

| Example | What it shows |
| --- | --- |
| [competition-robot](competition-robot) | A full robot: drive, odom pods, lift, claw, macros, autons, distance resets |
| [chassis-only](chassis-only) | Just the motions, used the same way as LemLib |
| [mechanisms-only](mechanisms-only) | Just the mechanisms, next to your own drive code |

The blank starter is [src/main.cpp](../src/main.cpp).

## Build one from this repo

    pros make EXAMPLE=competition-robot
    pros upload

Leave out `EXAMPLE` to build the blank starter.

## Use one in your own project

Install Echo in a PROS project, then copy the example's `src` and `include` folders over yours.

Check every port and measurement before running any of these.

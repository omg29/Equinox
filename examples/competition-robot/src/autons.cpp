#include "autons.hpp"
#include "macros.hpp"
#include "robot.hpp"

using namespace echo;

void testAuton() {
    bot.setPose(0, 0, 0);
    bot.moveToPoint(0, 24, 2000).slowBefore(8_in, 45).after(10_in, [] { lift.moveTo("alliance"); });
    bot.turnToHeading(90, 1000);
    bot.moveToPoint(0, 0, 2000, {.forwards = false});
    bot.waitUntilDone();
}

void progSkills() {
    // score pin 2.1
    bot.setPose(30, 0, 0);
    claw.close();

    lift.moveTo(50);
    bot.moveToPoint(30, 5, 750);
    bot.waitUntilDone();
    lift.moveTo(-3);
    pros::delay(1000);
    bot.moveToPoint(30, -1, 750, {.forwards = false, .maxSpeed = 50});
    bot.moveToPoint(30, 7, 750);
    bot.moveToPoint(30, -1, 750, {.forwards = false, .maxSpeed = 50});
    bot.waitUntilDone();
    lift.moveTo(50);
    bot.moveToPoint(bot.getPose().x, 14.5, 650);
    bot.turnToHeading(90, 450);
    bot.moveToPose(bot.getPose().x + 11, 14.5, 90, 750, {.lead = 0.1, .minSpeed = 90});
    bot.waitUntilDone();
    lift.moveTo(5);
    scorePin();
    pros::delay(400);

    for (int i = 0; i < 2; i++) {
        // reset on goal
        if (i == 0) bot.setPose(0, 0, bot.getPose().theta);
        else bot.setPose(0, 0, bot.getPose().theta - 90);
        pros::delay(50);

        claw.close();

        // get pin 2.2 / 2.3
        bot.moveToPoint(-8, 0, 650, {.forwards = false});
        pros::delay(200);
        lift.moveTo(0);
        bot.turnToPoint(7.3, 23.5, 350);
        bot.moveToPose(7.3, 23.5, bot.getPose().theta, 750, {.lead = 0.1, .maxSpeed = 60, .earlyExitRange = 12});
        bot.moveToPose(7.3, 23.5, bot.getPose().theta, 750, {.maxSpeed = 40});
        bot.waitUntilDone();
        lift.moveTo(50);

        // score pin 2.2 / 2.3
        bot.turnToHeading(180, 450);
        bot.moveToPose(7.3, 6, 180, 800, {.lead = 0.1, .maxSpeed = 100});
        bot.waitUntilDone();
        scorePin();
        pros::delay(250);
    }
}

void tuneTurn() { bot.autotuneTurn(); }

void tuneDrive() { bot.autotuneDrive(); }

void doNothing() {}

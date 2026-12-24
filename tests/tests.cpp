// Runs the real library against the fake robot in fake_pros.cpp. Usage: tests <name>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include "echo/api.hpp"
#include "echo/chassis/odom.hpp"

using namespace echo;

int failures = 0;

#define CHECK(condition, ...)                                                                                          \
    do {                                                                                                               \
        if (!(condition)) {                                                                                            \
            failures++;                                                                                                \
            std::printf("  FAILED line %d: %s  ", __LINE__, #condition);                                               \
            std::printf("" __VA_ARGS__);                                                                               \
            std::printf("\n");                                                                                         \
        }                                                                                                              \
    } while (0)

pros::MotorGroup leftMotors({-1, 2});
pros::MotorGroup rightMotors({3, -4});
pros::Imu imu(5);
Drivetrain drivetrain(&leftMotors, &rightMotors, 12, Omniwheel::NEW_325, 450, 2);
OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &imu);
Chassis chassis(drivetrain, {8, 0, 30, 3, 1, 100, 3, 500, 20}, {2, 0, 14, 3, 1, 100, 3, 500, 0}, sensors);
Bot bot(chassis, drivetrain);

Lift lift({7}, 8, {.kP = 1.5, .kD = 6, .minPos = 0, .maxPos = 400});
Catapult catapult({9}, 10, 90);
Piston piston('A');
AutonSelector selector;

void press(pros::controller_digital_e_t button, int controller = 0) {
    sim::buttonController = controller;
    sim::button = button;
    pros::delay(80);
    sim::button = -1;
}

void selectorAndRoute() {
    static std::string order;
    static Route route;
    route.section("one", 0, 0, 0, [] { order += "1"; })
        .section("two", 10, 20, 0, [] {
            order += "2";
            bot.moveToPoint(10, 40, 2500).then([] { order += "done "; });
        })
        .section("three", 0, 0, 0, [] { order += "3"; });
    selector.add("first", [] { order += "wrong"; });
    selector.add("route", [] { route.run(bot, "two"); });
    selector.start();
    selector.step(1);
    CHECK(selector.selected() == "route", "%s", selector.selected().c_str());
    selector.run();
    CHECK(order == "2done 3", "%s", order.c_str());
    const Pose p = bot.getPose();
    CHECK(std::fabs(p.x - 10) < 2 && std::fabs(p.y - 40) < 3, "at %.1f, %.1f", p.x, p.y);
}

void cancelOnlyDropsMotions() {
    static bool ran = false;
    bot.moveToPoint(0, 60, 4000).then([] { ran = true; });
    pros::delay(300);
    bot.cancel();
    bot.waitUntilDone();
    CHECK(!ran, "then() ran after a cancel");
    bot.turnToHeading(45, 1500).then([] { ran = true; });
    bot.waitUntilDone();
    CHECK(ran, "the next motion did not run");
    CHECK(std::fabs(chassis.getPose().theta - 45) < 5, "heading %.1f", chassis.getPose().theta);
}

void motionAfterCancel() {
    int skipped = 0;
    for (int i = 0; i < 25; i++) {
        bot.turnToHeading(i % 2 ? 90 : -90, 1500);
        pros::delay(30 + i % 10); // cancel at different moments of the 10 ms loop
        bot.cancel();
        bot.turnToHeading(i % 2 ? -90 : 90, 1500);
        pros::delay(40);
        if (!bot.stats().running) skipped++;
        bot.cancel();
        pros::delay(30);
    }
    CHECK(skipped == 0, "%d of 25 motions were skipped", skipped);
}

void motionFromCallback() {
    static std::string order;
    // the callback owns this. If starting a motion replaces the running callback, it dies while still in use
    static std::weak_ptr<int> watch;
    auto owned = std::make_shared<int>(1);
    watch = owned;
    bot.moveToPoint(0, 20, 2000)
        .after(5, [] { order += "a"; })
        .then([owned = std::move(owned)] {
            bot.turnToHeading(90, 1500).then([] { order += "c"; });
            order += watch.expired() ? "(callback was destroyed)" : "b";
        });
    bot.turnToHeading(0, 1500).then([] { order += "d"; });
    bot.waitUntilDone();
    CHECK(order == "abcd", "order was %s", order.c_str());
    CHECK(std::fabs(chassis.getPose().theta) < 5, "heading %.1f", chassis.getPose().theta);
    // a motion from after() waits for the one that's running
    bot.moveToPoint(0, 50, 2500).after(5, [] { bot.turnToHeading(90, 1500); });
    bot.waitUntilDone();
    CHECK(std::fabs(chassis.getPose().y - 50) < 4, "y %.1f", chassis.getPose().y);
    CHECK(std::fabs(chassis.getPose().theta - 90) < 5, "heading %.1f", chassis.getPose().theta);
}

void imuDropout() {
    bot.turnToHeading(180, 3000);
    pros::delay(150);
    sim::imuPlugged = false;
    pros::delay(150);
    sim::imuPlugged = true;
    bot.waitUntilDone();
    const Pose pose = chassis.getPose();
    CHECK(std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta), "pose is broken");
    CHECK(std::fabs(pose.theta - sim::heading()) < 4, "odom %.1f real %.1f", pose.theta, sim::heading());
    CHECK(std::fabs(sim::heading() - 180) < 6, "stopped at %.1f", sim::heading());
}

void catapultFromButton() {
    onPress(pros::E_CONTROLLER_DIGITAL_R1, [] { catapult.fire(300); });
    // loaded and resting exactly at the load angle, as if against a ratchet
    sim::motor(9).turns = 2.5;
    const double loaded = sim::degrees(10);
    CHECK(std::fabs(loaded - 90) < 1, "loaded at %.0f", loaded);
    press(pros::E_CONTROLLER_DIGITAL_R1);
    pros::delay(150);
    CHECK(sim::degrees(10) > loaded + 45, "didn't fire, at %.0f", sim::degrees(10));
    pros::delay(100);
    catapult.wait();
    pros::delay(300);
    const double angle = std::fmod(sim::degrees(10), 360);
    CHECK(sim::degrees(10) > loaded + 180 && angle > 60 && angle < 180, "didn't reload, at %.0f", sim::degrees(10));
}

void limits() {
    lift.move(60);
    pros::delay(2200);
    CHECK(lift.position() > 380 && lift.position() < 440, "move() went to %.0f", lift.position());
    lift.moveUntil([] { return false; }, 60);
    pros::delay(300);
    CHECK(lift.isDone(), "moveUntil still running at the limit");
    CHECK(lift.position() < 440, "moveUntil went to %.0f", lift.position());
    static bool unsafe = false;
    lift.addInterlock([](float target) { return !unsafe || target >= 200; });
    unsafe = true;
    lift.move(-40);
    pros::delay(1500);
    CHECK(lift.position() > 160 && lift.position() < 215, "interlock stopped it at %.0f", lift.position());
    lift.move(40);
    pros::delay(400);
    CHECK(lift.position() > 215, "can't leave the unsafe area, at %.0f", lift.position());
    // a moveTo that can't finish
    unsafe = false;
    sim::motor(7).stuck = true;
    lift.moveTo(50).timeout(300);
    pros::delay(500);
    CHECK(lift.isDone(), "moveTo ignored its timeout");
    CHECK(std::fabs(sim::motor(7).power) < 20, "still pushing with %.0f", sim::motor(7).power);
    sim::motor(7).stuck = false;
    // one that finishes in time keeps holding
    lift.moveTo(100).timeout(2500).wait();
    pros::delay(400);
    CHECK(std::fabs(lift.position() - 100) < 15, "at %.0f", lift.position());
}

void maxSpeed() {
    bot.moveToPoint(0, 20, 4000, {.maxSpeed = 40});
    bot.waitUntilDone();
    CHECK(sim::motor(2).highest <= 40, "moveToPoint used %.0f", sim::motor(2).highest);
    CHECK(std::fabs(chassis.getPose().y - 20) < 4, "y %.1f", chassis.getPose().y);
    bot.moveToPose(0, 40, 0, 4000, {.maxSpeed = 40});
    bot.waitUntilDone();
    CHECK(sim::motor(2).highest <= 40, "moveToPose used %.0f", sim::motor(2).highest);
}

void mirror() {
    bot.mirror(true);
    bot.setPose(10, 0, 0);
    CHECK(std::fabs(bot.getPose().x - 10) < 0.1, "getPose x %.1f", bot.getPose().x);
    CHECK(std::fabs(chassis.getPose().x + 10) < 0.1, "real x %.1f", chassis.getPose().x);
    std::string text;
    for (int i = 0; i <= 30; i++) // curves toward +x
        text += std::to_string(10 + i * i * 0.012) + ", " + std::to_string(i) + ", " + (i == 30 ? "0" : "50") + "\n";
    text += "endData\n";
    asset path {reinterpret_cast<std::uint8_t*>(text.data()), text.size()};
    bot.follow(path, 8, 3000);
    bot.waitUntilDone();
    CHECK(chassis.getPose().y > 20, "y %.1f", chassis.getPose().y);
    CHECK(chassis.getPose().x < -15, "path wasn't mirrored, real x %.1f", chassis.getPose().x);
}

void followExtras() {
    static float middle = 0, near = 0;
    std::string text;
    for (int i = 0; i <= 60; i++) text += "0, " + std::to_string(i) + ", " + (i == 60 ? "0" : "100") + "\n";
    text += "endData\n";
    asset path {reinterpret_cast<std::uint8_t*>(text.data()), text.size()};
    bot.follow(path, 10, 5000)
        .after(20, [] { middle = chassis.getPose().y; })
        .before(10, [] { near = chassis.getPose().y; })
        .slowBefore(20, 30);
    CHECK(chassis.getPose().y < 10, "follow waited until it was done");
    double early = 0, late = 0;
    while (bot.stats().running) {
        const float y = chassis.getPose().y;
        if (y > 20 && y < 38) early = std::max(early, sim::motor(2).power);
        if (y > 52) late = std::max(late, sim::motor(2).power);
        pros::delay(5);
    }
    CHECK(early > 90 && late > 0 && late <= 31, "%.0f power early, %.0f late", early, late);
    CHECK(std::fabs(middle - 20) < 3 && std::fabs(near - 50) < 3, "after at %.1f, before at %.1f", middle, near);
    CHECK(std::fabs(chassis.getPose().y - 60) < 4, "ended at %.1f", chassis.getPose().y);
}

void remembers() {
    static float same = 2, edited = 5;
    std::ofstream(ECHO_USD "echo.txt") << "auton\tright side\ntuner same\t2 |3.5 \ntuner edited\t4 |9 \nother\tkept\n";
    sim::card = true;
    selector.add("left side", [] {});
    selector.add("right side", [] {});
    selector.add("skills", [] {});
    selector.start();
    CHECK(selector.selected() == "right side", "%s", selector.selected().c_str());
    Tuner tuner;
    tuner.add("same", same, 0.5).add("edited", edited, 0.5);
    tuner.start();
    CHECK(same == 3.5f, "saved gain not used, %.2f", same);
    CHECK(edited == 5, "the saved gain beat the edited code, %.2f", edited);
    selector.step(1);
    press(pros::E_CONTROLLER_DIGITAL_UP);
    CHECK(same == 4, "tuner didn't change it, %.2f", same);
    bot.autotuneTurn(1);
    pros::delay(1000); // it saves once things settle
    std::ifstream file(ECHO_USD "echo.txt");
    const std::string text((std::istreambuf_iterator<char>(file)), {});
    for (const char* line : {"auton\tskills\n", "tuner same\t2 |4 \n", "other\tkept\n", "turn gains\t2 0 14 |"})
        CHECK(text.find(line) != text.npos, "%s", text.c_str());
}

void slowBeforeWall() {
    pros::Distance front(6);
    sim::wall = 60;
    bot.driveUntil(front, 6, 4000, 100).slowBefore(20, 30);
    double early = 0, late = 0;
    while (bot.stats().running) {
        const float y = chassis.getPose().y;
        if (y > 15 && y < 30) early = std::max(early, sim::motor(2).power);
        if (y > 46) late = std::max(late, sim::motor(2).power);
        pros::delay(5);
    }
    CHECK(early > 85, "only %.0f power far from the wall", early);
    CHECK(late > 0 && late <= 30, "%.0f power near the wall", late);
    CHECK(std::fabs(chassis.getPose().y - 54) < 5, "stopped at %.1f", chassis.getPose().y);
}

void stick(bool stuck) {
    for (int p = 1; p <= 4; p++) sim::motor(p).stuck = stuck;
}

void collisionExit() {
    static bool ran = false;
    bot.moveToPoint(0, 60, 5000).collision(true, 400).then([] { ran = true; });
    while (chassis.getPose().y < 20) pros::delay(5);
    stick(true); // a wall
    std::uint32_t start = pros::millis();
    pros::delay(250);
    CHECK(bot.stats().running && sim::motor(2).power > 20, "stopped pushing too early");
    bot.waitUntilDone();
    const int took = pros::millis() - start;
    CHECK(took > 350 && took < 700, "took %d ms", took);
    CHECK(bot.collided() && ran, "collided %d, then() %d", bot.collided(), ran);
    // off by default, so this one keeps pushing
    bot.moveToPoint(0, 60, 1200);
    pros::delay(900);
    CHECK(bot.stats().running, "ended without collision()");
    bot.waitUntilDone();
    CHECK(!bot.collided());
    stick(false);
    // a clear path must not count as a collision
    bot.moveToPoint(0, 60, 3000, {.maxSpeed = 40}).collision(true, 300).wait();
    CHECK(!bot.collided() && std::fabs(chassis.getPose().y - 60) < 3, "false alarm at %.1f", chassis.getPose().y);
    bot.turnToHeading(90, 2000).collision(true, 300).wait();
    CHECK(!bot.collided() && std::fabs(chassis.getPose().theta - 90) < 5, "false alarm at %.1f", chassis.getPose().theta);
}

void collisionSlip() {
    // the wheels spin freely, but the tracking wheel doesn't move
    static pros::Rotation rotation(12);
    static TrackingWheel wheel(&rotation, Omniwheel::NEW_2, 0);
    static TrackingWheel drive(&rightMotors, Omniwheel::NEW_325, 6, 450);
    sim::link(12, 13, 1);
    echo::setSensors(OdomSensors(&wheel, &drive, nullptr, nullptr, &imu), drivetrain);
    pros::delay(50);
    const std::uint32_t start = pros::millis();
    bot.moveToPoint(0, 60, 4000).collision(true, 400).wait();
    const int took = pros::millis() - start;
    CHECK(sim::motor(2).turns > 1, "the wheels didn't spin");
    CHECK(bot.collided() && took < 1200, "took %d ms", took);
}

void slowAfterAndBefore() {
    static float firedAt = 0;
    bot.moveToPoint(0, 60, 4000).slowAfter(25, 40).before(10, [] { firedAt = chassis.getPose().y; });
    double early = 0, late = 0;
    while (bot.stats().running) {
        const float y = chassis.getPose().y;
        if (y < 24) early = std::max(early, sim::motor(2).power);
        if (y > 38) late = std::max(late, sim::motor(2).power);
        pros::delay(5);
    }
    CHECK(early > 100, "only %.0f power before", early);
    CHECK(late > 0 && late <= 40, "%.0f power after", late);
    CHECK(firedAt > 49 && firedAt < 53, "before() ran at %.1f", firedAt);
    // the long way round: 270 degrees, so 30 before the target is at -240
    static float turnedTo = 0;
    bot.turnToHeading(90, 4000, {.direction = AngularDirection::CCW_COUNTERCLOCKWISE}).before(30, [] {
        turnedTo = chassis.getPose().theta;
    });
    bot.waitUntilDone();
    CHECK(turnedTo < -235 && turnedTo > -262, "before() ran at %.1f", turnedTo);
}

void mirrorDirection() {
    bot.mirror(true);
    bot.turnToHeading(90, 4000, {.direction = AngularDirection::CW_CLOCKWISE}).wait();
    CHECK(std::fabs(chassis.getPose().theta + 90) < 5, "mirrored turn ended at %.1f", chassis.getPose().theta);
}

std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> cells(1);
    for (char c : line)
        if (c == ',') cells.emplace_back();
        else cells.back() += c;
    return cells;
}

void logging() {
    lift.name = "li,ft\""; // must not break the file
    piston.name = "wing";
    robotModel().body(14, 16, 10).slide(lift, {.y = -2, .z = 5, .length = 20, .angle = 90}).arm(piston, {.on = "li,ft\""});
    logValue("answer", [] { return -0.042f; });
    sim::card = true;
    CHECK(startLogging(bot), "didn't start");
    bot.moveToPoint(0, 24, 2000).after(5, [] { piston.extend(); });
    lift.moveTo(200);
    logEvent("hello, world");
    bot.waitUntilDone();
    pros::delay(1300); // it saves once a second

    std::ifstream file(ECHO_USD "run001.csv");
    std::string line;
    std::getline(file, line);
    CHECK(line.find(R"("body":[14,16,10])") != line.npos, "%s", line.c_str());
    CHECK(line.find(R"({"id":"li_ft_","piston":false,"kind":"slide","shape":[0,-2,5,20,0,90,0],"on":""})") != line.npos,
          "%s", line.c_str());
    CHECK(line.find(R"({"id":"mech2","piston":false,"kind":"arm"})") != line.npos, "%s", line.c_str());
    std::getline(file, line);
    const std::vector<std::string> head = split(line);
    auto column = [&](const char* name) { return std::find(head.begin(), head.end(), name) - head.begin(); };
    for (const char* name : {"field_x", "speed", "c1_buttons", "c2_lx", "li_ft__pos", "mech2_temp", "wing", "m1_rpm",
                             "m7_mv", "rotation8_deg", "answer", "event"})
        CHECK(column(name) < static_cast<int>(head.size()), "no column %s", name);
    if (failures > 0) return;
    int rows = 0, last = 0, widest = 0;
    float y = 0, height = 0;
    bool wing = false, event = false;
    while (std::getline(file, line)) {
        const auto cells = split(line);
        CHECK(cells.size() == head.size(), "%d cells, not %d", (int)cells.size(), (int)head.size());
        if (cells.size() != head.size()) break;
        const int ms = std::stoi(cells[0]);
        if (rows++ > 0) widest = std::max(widest, ms - last);
        last = ms;
        y = std::stof(cells[column("y")]);
        height = std::stof(cells[column("li_ft__pos")]);
        wing = cells[column("wing")] == "1";
        event = event || cells[column("event")].find("hello  world") != std::string::npos;
        CHECK(cells[column("answer")] == "-0.042", "%s", cells[column("answer")].c_str());
        CHECK(cells[column("field_x")].empty() && cells[column("c2_lx")].empty(), "missing data isn't blank");
    }
    CHECK(rows > 15 && widest < 120, "%d rows, up to %d ms apart", rows, widest);
    CHECK(std::fabs(y - 24) < 3 && std::fabs(height - 200) < 15 && wing && event, "y %.1f lift %.1f wing %d event %d", y,
          height, wing, event);
}

void waitUntilDistance() {
    bot.profileDrive(40, 3000);
    bot.waitUntil(15);
    CHECK(chassis.getPose().y >= 14 && chassis.getPose().y < 25, "profileDrive y %.1f", chassis.getPose().y);
    bot.waitUntilDone();
    bot.moveToPoint(0, 70, 3000);
    bot.waitUntil(10);
    const float y = chassis.getPose().y;
    CHECK(y > 45 && y < 60, "moveToPoint y %.1f", y);
    bot.waitUntilDone();
    const float heading = chassis.getPose().theta;
    bot.pivot(90, 2500);
    bot.waitUntil(30);
    const float turned = chassis.getPose().theta - heading;
    CHECK(turned > 25 && turned < 60, "pivot from %.1f turned %.1f", heading, turned);
    bot.waitUntil(1000); // farther than it will ever go
    CHECK(!bot.stats().running, "returned before the motion ended");
    // a motion that hasn't started yet: step mode holds it until A is pressed
    bot.setPose(0, 0, 0);
    bot.stepMode = true;
    pros::Task starter([] { bot.moveToPoint(0, 40, 3000); });
    pros::delay(100);
    pros::Task presser([] {
        pros::delay(200);
        press(pros::E_CONTROLLER_DIGITAL_A, 0);
    });
    bot.waitUntil(10);
    CHECK(chassis.getPose().y > 8, "didn't wait for it to start, y %.1f, motion %d, running %d", chassis.getPose().y,
          bot.stats().motion, bot.stats().running);
    bot.stepMode = false;
}

void logLevels() {
    static std::string seen;
    struct Sink : BaseSink {
            Sink() { setFormat("{message}"); }

            void sendMessage(const Message& message) override { seen += message.message; }
    } sink;
    auto all = [&] {
        seen.clear();
        sink.debug("d");
        sink.info("i");
        sink.warn("w");
        return seen;
    };
    sink.setLowestLevel(Level::DEBUG);
    CHECK(all() == "diw", "debug shows %s", seen.c_str());
    sink.setLowestLevel(Level::INFO);
    CHECK(all() == "iw", "info shows %s", seen.c_str());
}

#ifndef OLD_ECHO
void partnerController() {
    piston.bind(pros::E_CONTROLLER_DIGITAL_A, pros::E_CONTROLLER_PARTNER);
    onPress(pros::E_CONTROLLER_DIGITAL_A, [] {});
    CHECK(buttonClashes().empty(), "clash: %s", buttonClashes().c_str());
    press(pros::E_CONTROLLER_DIGITAL_A, 0);
    CHECK(!piston.isExtended(), "master fired it");
    pros::delay(50);
    press(pros::E_CONTROLLER_DIGITAL_A, 1);
    CHECK(piston.isExtended(), "partner didn't fire it");
}
#endif

int main(int argc, char** argv) {
    const std::map<std::string, void (*)()> tests {{"selectorAndRoute", selectorAndRoute},
                                                   {"cancelOnlyDropsMotions", cancelOnlyDropsMotions},
                                                   {"motionAfterCancel", motionAfterCancel},
                                                   {"motionFromCallback", motionFromCallback},
                                                   {"imuDropout", imuDropout},
                                                   {"catapultFromButton", catapultFromButton},
                                                   {"limits", limits},
                                                   {"maxSpeed", maxSpeed},
#ifndef OLD_ECHO
                                                   {"partnerController", partnerController},
#endif
                                                   {"slowBeforeWall", slowBeforeWall},
                                                   {"waitUntilDistance", waitUntilDistance},
                                                   {"collisionExit", collisionExit},
                                                   {"logging", logging},
                                                   {"collisionSlip", collisionSlip},
                                                   {"slowAfterAndBefore", slowAfterAndBefore},
                                                   {"mirrorDirection", mirrorDirection},
                                                   {"logLevels", logLevels},
                                                   {"followExtras", followExtras},
                                                   {"remembers", remembers},
                                                   {"mirror", mirror}};
    if (argc < 2) {
        for (const auto& [name, fn] : tests) std::printf("%s\n", name.c_str());
        return 0;
    }
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    sim::left = {-1, 2};
    sim::right = {3, -4};
    sim::link(8, 7, 0.15); // geared down to 90 rpm
    sim::link(10, 9, 0.1);
    sim::start();
    echo::start();
    chassis.calibrate();
    pros::delay(100);
    tests.at(argv[1])();
    std::_Exit(failures == 0 ? 0 : 1);
}

#ifndef COMMANDS_H
#define COMMANDS_H

enum CommandType {
    CMD_NONE,
    CMD_HOME,
    CMD_MOVE_POS,
    CMD_MOVE_PRESET,
    CMD_STOP,
    CMD_RELOAD_CONFIG
};

struct MotionCommand {
    CommandType type;
    float value;
    char preset[32];
};

#endif // COMMANDS_H

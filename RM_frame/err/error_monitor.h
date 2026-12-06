

#ifndef WBR_MINI_ERROR_HANDLE_H
#define WBR_MINI_ERROR_HANDLE_H

namespace Error {
    typedef enum ErrorType {
        NO_ERROR,
        RUNTIME_ERROR,
        COMMAND_ERROR // 比如高腿爬行之类的
    }Error_e;
};

#endif //WBR_MINI_ERROR_HANDLE_H

#ifndef ERROR_HANDLING_H
#define ERROR_HANDLING_H

#ifdef __cplusplus
extern "C"
{
#endif

    [[noreturn]] void User_Error_Handler();

#ifdef __cplusplus
}
#endif


extern bool Is_Handling_Error;
extern bool Has_Assertion_Error;

#endif  // ERROR_HANDLING_H

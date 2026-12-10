#ifndef HOST_LWIP_SOCKETS_H
#define HOST_LWIP_SOCKETS_H
#ifdef _WIN32
#include <winsock2.h>
typedef int socklen_t;
#define SHUT_RDWR SD_BOTH
#define close closesocket
static inline int host_setsockopt(SOCKET socket, int level, int option,
                                  const void *value, int length)
{
    return setsockopt(socket, level, option, (const char *)value, length);
}
#define setsockopt host_setsockopt
#else
#include <sys/socket.h>
#include <unistd.h>
#endif
#endif

#ifndef HOST_LWIP_INET_H
#define HOST_LWIP_INET_H
#ifdef _WIN32
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#endif
#endif

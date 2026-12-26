/*-
 * Copyright (c) 2012-2013 Jan Breuer,
 *
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE AUTHORS OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
 * OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
 * IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/**
 * @file   main.c
 * @date   Thu Nov 15 10:58:45 UTC 2012
 *
 * @brief  TCP/IP SCPI Server
 *
 *
 */

#include <stdio.h>
//#include <stdlib.h>
//#include <string.h>

#include "lwip/tcpip.h"
#include "freertos/FreeRTOS.h"
//#include "task.h"
#include "esp_system.h"
#include "lwip/tcp.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#include "scpi/scpi.h"
#include "scpi-def.h"
#include <string.h>
#include <errno.h>
#include "analog.h"
#include "display.h"
#include "app-config.h"


/* a global output buffer to collect output data until it will be 'flushed' */
#define SCPI_OUPUT_BUFFER_SIZE      2048
char SCPI_outputBuffer[SCPI_OUPUT_BUFFER_SIZE];
unsigned int SCPI_outputBuffer_idx = 0;


static void send_all(int fd, const char *data, size_t tot) {
    size_t done = 0;
    while (done < tot) {
        int n = write(fd, data + done, tot - done);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                vTaskDelay(1);
                continue;
            }
            break;
        }
        done += n;
    }
}

// On SCPI_RIGOL_PORT every reply starts with its length, 4 bytes, little endian. sigrok's
// plain "tcp-raw" can't see where a reply ends, and gives up after one frame.
static bool framed;
static size_t reply_left;               // of a reply whose length was sent already

static void send_length(int fd, size_t n) {
    const char b[4] = { n & 255, (n >> 8) & 255, (n >> 16) & 255, (n >> 24) & 255 };
    send_all(fd, b, 4);
}

// For replies that are not sent in one piece: the size, with the newline
void scpi_reply_size(size_t total) {
    if (!framed) return;
    send_length(*(int *) (scpi_context.user_context), total);
    reply_left = total;
}

static void send_reply(int fd, const char *data, size_t n) {
    if (framed && n > 0) {
        if (reply_left == 0) send_length(fd, n);
        else reply_left -= n < reply_left ? n : reply_left;
    }
    send_all(fd, data, n);
}

void scpi_release_capture(void);        // scpi-def.c

size_t SCPI_Write(scpi_t * context, const char * data, size_t len) {

    if (len >= SCPI_OUPUT_BUFFER_SIZE / 2 && context->user_context != NULL) {
        // A block of samples: straight from the capture buffer to the socket
        SCPI_Flush(context);
        send_reply(*(int *) (context->user_context), data, len);
        return len;
    }
    if ((SCPI_outputBuffer_idx + len) > (SCPI_OUPUT_BUFFER_SIZE - 1) && context->user_context != NULL) {
        SCPI_Flush(context);
    }
    if ((SCPI_outputBuffer_idx + len) > (SCPI_OUPUT_BUFFER_SIZE - 1)) {
        len = (SCPI_OUPUT_BUFFER_SIZE - 1) - SCPI_outputBuffer_idx; /* limit length to left over space */
        /* apparently there is no mechanism to cope with buffers that are too small */
    }
    memcpy(&SCPI_outputBuffer[SCPI_outputBuffer_idx], data, len);
    SCPI_outputBuffer_idx += len;

    SCPI_outputBuffer[SCPI_outputBuffer_idx] = '\0';
    /* return fwrite(data, 1, len, stdout); */
   return len;
    /*
    (void) context;

    if (context->user_context != NULL) {
        int fd = *(int *) (context->user_context);
        return write(fd, data, len);
    }
    */
    return 0;
}

scpi_result_t SCPI_Flush(scpi_t * context) {
    //(void) context;
    if (context->user_context != NULL) {
        int fd = *(int *) (context->user_context);
        //SCPI_outputBuffer[SCPI_outputBuffer_idx] = 0x0;
        //SCPI_outputBuffer_idx++;

        // Hmmm??? ACHTUNG
        //SCPI_outputBuffer[SCPI_outputBuffer_idx] = 0x0a;
        //SCPI_outputBuffer_idx++;

        int tot=SCPI_outputBuffer_idx;
        send_reply(fd, SCPI_outputBuffer, tot);
        SCPI_outputBuffer_idx=0;

    }

    return SCPI_RES_OK;
}

int SCPI_Error(scpi_t * context, int_fast16_t err) {
    (void) context;
    /* BEEP */
    fprintf(stderr, "**ERROR: %d, \"%s\"\r\n", (int16_t) err, SCPI_ErrorTranslate(err));
    return 0;
}

scpi_result_t SCPI_Control(scpi_t * context, scpi_ctrl_name_t ctrl, scpi_reg_val_t val) {
    (void) context;

    if (SCPI_CTRL_SRQ == ctrl) {
        fprintf(stderr, "**SRQ: 0x%X (%d)\r\n", (unsigned)val, (int)val);
    } else {
        fprintf(stderr, "**CTRL %02x: 0x%X (%d)\r\n", (unsigned)ctrl, (unsigned)val, (int)val);
    }
    return SCPI_RES_OK;
}

scpi_result_t SCPI_Reset(scpi_t * context) {
    (void) context;

    fprintf(stderr, "**Reset\r\n");
    return SCPI_RES_OK;
}

scpi_result_t SCPI_SystemCommTcpipControlQ(scpi_t * context) {
    (void) context;

    return SCPI_RES_ERR;
}

static int createServer(int port) {
    int fd;
    int rc;
    int on = 1;
    struct sockaddr_in servaddr;

    /* Configure TCP Server */
    memset(&servaddr, 0, sizeof (servaddr));
    servaddr.sin_family = AF_INET;
    servaddr.sin_addr.s_addr = htonl(INADDR_ANY);
    servaddr.sin_port = htons(port);

    /* Create socket */
    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        perror("socket() failed");
        exit(-1);
    }

    /* Set address reuse enable */
    rc = setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, (char *) &on, sizeof (on));
    if (rc < 0) {
        perror("setsockopt() failed");
        close(fd);
        exit(-1);
    }

    /* Set non blocking */
    rc = ioctl(fd, FIONBIO, (char *) &on);
    if (rc < 0) {
        perror("ioctl() failed");
        close(fd);
        exit(-1);
    }

    /* Bind to socket */
    rc = bind(fd, (struct sockaddr *) &servaddr, sizeof (servaddr));
    if (rc < 0) {
        perror("bind() failed");
        close(fd);
        exit(-1);
    }

    /* Listen on socket */
    listen(fd, 1);
    if (rc < 0) {
        perror("listen() failed");
        close(fd);
        exit(-1);
    }

    return fd;
}

static int waitServer(int fd) {
    fd_set fds;
    struct timeval timeout;
    int rc;
    int max_fd;

    FD_ZERO(&fds);
    max_fd = fd;
    FD_SET(fd, &fds);

    timeout.tv_sec = 2;
    timeout.tv_usec = 0;

    taskYIELD();
    rc = select(max_fd + 1, &fds, NULL, NULL, &timeout);

    return rc;
}

/*
 *
 */
static void scpi_server_thread(void *arg) {
    int rc;

    int listenfd;
    char smbuffer[1024];

    /* user_context will be pointer to socket */
    scpi_context.user_context = NULL;

    SCPI_Init(&scpi_context,
            scpi_commands,
            &scpi_interface,
            scpi_units_def,
            SCPI_IDN1, SCPI_IDN2, SCPI_IDN3, SCPI_IDN4,
            scpi_input_buffer, SCPI_INPUT_BUFFER_LENGTH,
            scpi_error_queue_data, SCPI_ERROR_QUEUE_SIZE);

    listenfd = createServer(SCPI_PORT);
    int rigolfd = createServer(SCPI_RIGOL_PORT);

    while (1) {
        int clifd;
        struct sockaddr_in cliaddr;
        socklen_t clilen;
        vTaskDelay(pdMS_TO_TICKS(200));

        clilen = sizeof (cliaddr);
        clifd = accept(listenfd, (struct sockaddr *) &cliaddr, &clilen);

        framed = clifd < 0;
        if (framed) {
            clilen = sizeof (cliaddr);
            clifd = accept(rigolfd, (struct sockaddr *) &cliaddr, &clilen);
        }
        if (clifd < 0) continue;
        reply_left = 0;
        set_sigrok_client(false);

        printf("Connection established %s, port %d%s\r\n", inet_ntoa(cliaddr.sin_addr),
               framed ? SCPI_RIGOL_PORT : SCPI_PORT, framed ? " (tcp-rigol)" : "");
        int nodelay = 1;                    // don't hold back the end of a reply
        setsockopt(clifd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        scpi_context.user_context = &clifd;
        SCPI_outputBuffer_idx = 0;
        display_set_client(true);

        while (1) {
            rc = waitServer(clifd);
            if (rc < 0) { /* failed */
                perror("  recv() failed");
                break;
            }
            if (rc == 0) { /* timeout */
                SCPI_Input(&scpi_context, NULL, 0);
            }
            if (rc > 0) { /* something to read */
                rc = recv(clifd, smbuffer, sizeof (smbuffer), 0);
                if (rc < 0) {
                    if (errno != EWOULDBLOCK) {
                        perror("  recv() failed");
                        break;
                    }
                } else if (rc == 0) {
                    printf("Connection closed\r\n");
                    break;
                } else {
                    // To debug input
                    //smbuffer[rc]=0;
                    //printf("%s\n",smbuffer);
                    SCPI_Input(&scpi_context, smbuffer, rc);
                }
            }
        }

        close(clifd);
        scpi_context.user_context = NULL;
        display_set_client(false);
        scpi_release_capture();
    }

    return;
}

#define SCPI_THREAD_PRIO (tskIDLE_PRIORITY + 2)


extern TaskHandle_t xTaskList[20];
extern uint8_t xtaskListCounter;

void scpi_server_init(TaskHandle_t *pvCreatedTask) {
    printf("scpi server thread\n");
    // Not on the core that samples, when that is core 1
    xTaskCreatePinnedToCore(scpi_server_thread, "SCPI", 8192, NULL, SCPI_THREAD_PRIO, &xTaskList[xtaskListCounter++],
                            SAMPLER_CORE == 1 ? 0 : tskNO_AFFINITY);
}

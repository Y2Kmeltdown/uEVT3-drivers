/********************************** (C) COPYRIGHT *******************************
 * File Name          : evt3_camera.c
 * Description        : IDS uEye XCP-E camera host driver.
 *                      Phase 1: SuperSpeed enumeration + identity check.
 *                      Phase 2: full register-level init sequence, transcribed
 *                      from the Rust reference driver (table-driven), plus
 *                      streaming start/stop.
 *
 * Protocol transcription reference: neuromorphic-drivers
 *   drivers/src/devices/prophesee_evk4.rs
 *   ("Rust l.NNN" comments below point at lines in that file, revision
 *    as checked out in neuromorphic-drivers/)
 *
 * Extracted from an earlier all-in-one firmware (not part of this repo) - this
 * is the driver half only (app/board glue - UART command loop, SD mount,
 * stack diagnostics - stays with each consuming project, not here).
 *******************************************************************************/

#include <stdio.h>
#include <string.h>
#include "evt3_camera.h"
#include "debug.h"          /* Delay_Us / Delay_Ms */
#include <stdarg.h>

/* Driver messages go through here: to printf() by default, or to the hook set with
 * EvtCam_SetLogHook() (a core with no UART of its own can forward them elsewhere). */
static void (*sLogHook)(const char *msg);
void EvtCam_SetLogHook(void (*hook)(const char *msg)) { sLogHook = hook; }

static void EvtCam_Log(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    if (sLogHook) {
        char line[112];
        vsnprintf(line, sizeof(line), fmt, ap);
        sLogHook(line);
    } else {
        vprintf(fmt, ap);
    }
    va_end(ap);
}

/* Buffers used with the USBSS DMA must be 4-byte aligned. */
static uint8_t  camBuf[512]  __attribute__((aligned(4)));
static uint8_t  cmdBuf[64]   __attribute__((aligned(4)));
static uint8_t  strBuf[1024] __attribute__((aligned(4)));   /* one SS bulk packet */

/* 5-bit bulk transaction sequence numbers, one per endpoint/direction. */
static uint8_t  seqStream, seqCmdOut, seqCmdIn;

/* USB IDs of the cameras this driver accepts. Only the first row has been verified on hardware. */
typedef struct { uint16_t vid, pid; const char *name; } CamId;
static const CamId camIds[] = {
    { 0x1409, 0x8E00, "IDS uEye XCP-E / XLS-E (verified)" },
    { 0x04B4, 0x00F4, "Prophesee EVK4 (untested)" },
    { 0x04B4, 0x00F5, "Prophesee EVK4 (untested)" },
    { 0x31F7, 0x0003, "SilkyEvCam HD (untested)" },
    { 0x31F7, 0x0004, "SilkyEvCam HD Lite (untested)" },
};

/* Parsed descriptor info. */
static uint8_t  camCfgValue;
static uint8_t  camStrMfgr, camStrProduct;
static uint8_t  camBurstStream = 1, camBurstCmd = 1;

/*********************************************************************
 * @fn      EvtCam_Init
 * @brief   One-time USBSS host bring-up. Call once at startup, before
 *          EvtCam_Enumerate(). Deliberately never touches the USB2 HS
 *          host and never disables SWD - see this file's own header
 *          comment (evt3_camera.h) for why.
 */
uint8_t EvtCam_Init(void)
{
    USBSS_PLL_Init(ENABLE);
    RCC_HBPeriphClockCmd(RCC_HBPeriph_USBSS, ENABLE);
    RCC_PIPECmd(ENABLE);
    gDeviceConnectstatus = 0;
    gDeviceUsbType = 0;
    NVIC_EnableIRQ(USBSS_LINK_IRQn);
    USBSSH_Init();
    return USB_INT_SUCCESS;
}

/*********************************************************************
 * @fn      Camera_CtrlRead
 * @brief   Control-IN transfer with a data stage.
 */
static uint8_t Camera_CtrlRead(uint8_t *setup, uint8_t *data, uint16_t len)
{
    uint16_t l = len;
    return U30HostCtrlTransfer(setup, data, &l);
}

/*********************************************************************
 * @fn      Camera_GetString
 * @brief   Read a string descriptor (UTF-16LE) and convert to ASCII.
 */
static uint8_t Camera_GetString(uint8_t index, char *out, uint16_t outMax)
{
    uint8_t setup[8] = { 0x80, 0x06, index, 0x03, 0x09, 0x04, 0xFF, 0x00 };
    uint8_t status;
    uint16_t i, n;

    status = Camera_CtrlRead(setup, camBuf, 0xFF);
    if (status != USB_INT_SUCCESS) return status;

    n = camBuf[0];                      /* bLength */
    if (n < 2) { out[0] = 0; return USB_INT_SUCCESS; }
    n = (n - 2) / 2;                    /* number of UTF-16 chars */
    if (n >= outMax) n = outMax - 1;
    for (i = 0; i < n; i++) {
        uint8_t c = camBuf[2 + i * 2];  /* low byte (chars are ASCII-range) */
        out[i] = (c >= 0x20 && c < 0x7F) ? c : '?';
    }
    out[n] = 0;
    return USB_INT_SUCCESS;
}

/*********************************************************************
 * @fn      Camera_ParseConfig
 * @brief   Walk the configuration descriptor; verify the three bulk
 *          endpoints (0x81 stream, 0x02 cmd OUT, 0x82 cmd IN) and pick
 *          up SS companion bMaxBurst values.
 */
static uint8_t Camera_ParseConfig(uint8_t *buf, uint16_t len)
{
    uint16_t pos;
    uint8_t  foundStream = 0, foundCmdOut = 0, foundCmdIn = 0;
    uint8_t  lastEp = 0;

    if (len < 9) return USB_INT_DISK_ERR;
    camCfgValue = buf[5];               /* bConfigurationValue */

    pos = 9;
    while (pos + 2 <= len) {
        uint8_t dlen  = buf[pos];
        uint8_t dtype = buf[pos + 1];
        if (dlen < 2 || pos + dlen > len) break;

        if (dtype == 0x05 && dlen >= 7) {           /* ENDPOINT */
            uint8_t epAddr = buf[pos + 2];
            uint8_t epNum  = epAddr & 0x0F;
            uint8_t epIn   = epAddr & 0x80;
            lastEp = epNum;
            if (epNum == CAM_EP_STREAM && epIn) {
                foundStream = 1;
            } else if (epNum == CAM_EP_CMD && !epIn) {
                foundCmdOut = 1;
            } else if (epNum == CAM_EP_CMD && epIn) {
                foundCmdIn = 1;
            }
        } else if (dtype == 0x30 && dlen >= 3) {    /* SS EP companion */
            uint8_t burst = (buf[pos + 2] & 0x1F) + 1;
            if (lastEp == CAM_EP_STREAM) camBurstStream = burst;
            if (lastEp == CAM_EP_CMD)    camBurstCmd = burst;
        }
        pos += dlen;
    }

    return (foundStream && foundCmdOut && foundCmdIn) ? USB_INT_SUCCESS : USB_INT_DISK_ERR;
}

/*********************************************************************
 * @fn      Camera_CmdOut
 * @brief   Send a command packet on EP 0x02.
 */
static uint8_t Camera_CmdOut(uint8_t *data, uint32_t len)
{
    uint32_t l = len;
    uint8_t status = U30HOST_Issue_Bulk(CAM_EP_CMD, &seqCmdOut, 1, data, &l, U30_PID_OUT, 1);
    if (status == USB_INT_SUCCESS) seqCmdOut++;
    return status;
}

/*********************************************************************
 * @fn      Camera_CmdIn
 * @brief   Receive a command reply packet on EP 0x82. Returns actual size.
 */
static uint8_t Camera_CmdIn(uint8_t *data, uint32_t *len)
{
    uint8_t status = U30HOST_Issue_Bulk(CAM_EP_CMD, &seqCmdIn, 1, data, len, U30_PID_IN, 1);
    if (status == USB_INT_SUCCESS) seqCmdIn++;
    return status;
}

/*********************************************************************
 * @fn      EvtCam_Enumerate
 * @brief   Enumerate and identify the IDS XCP-E camera.
 */
uint8_t EvtCam_Enumerate(void)
{
    uint8_t  status;
    uint16_t len;
    uint32_t l32;
    char     str[64];

    seqStream = seqCmdOut = seqCmdIn = 0;
    camBurstStream = camBurstCmd = 1;

    /* --- Set Address ------------------------------------------------- */
    USBSSH->USB_CONTROL &= 0x00ffffff;              /* address 0 */
    mDelaymS(1);
    status = U30HOST_SetAddress(CAM_DEV_ADDR);
    EvtCam_Log("[CAM] SetAddress=%02x\r\n", status);
    if (status != USB_INT_SUCCESS) return status;
    mDelaymS(10);

    /* --- Device Descriptor ------------------------------------------- */
    len = 0x12;
    status = U30OST_GetDeviceDescr(camBuf, &len);
    if (status != USB_INT_SUCCESS) { EvtCam_Log("[CAM] GetDevDescr err %02x\r\n", status); return status; }

    {
        uint16_t vid = camBuf[8]  | (camBuf[9]  << 8);
        uint16_t pid = camBuf[10] | (camBuf[11] << 8);
        EvtCam_Log("[CAM] VID:PID = %04x:%04x\r\n", vid, pid);
        uint32_t k;
        for (k = 0; k < sizeof(camIds) / sizeof(camIds[0]); k++)
            if (vid == camIds[k].vid && pid == camIds[k].pid) break;
        if (k == sizeof(camIds) / sizeof(camIds[0])) {
            EvtCam_Log("[CAM] unsupported USB device (not an EVK4-protocol camera), giving up\r\n");
            return USB_INT_DISK_ERR;
        }
        EvtCam_Log("[CAM] device: %s\r\n", camIds[k].name);
        camStrMfgr    = camBuf[14];
        camStrProduct = camBuf[15];
    }
    mDelaymS(20);

    /* --- Configuration Descriptor ------------------------------------ */
    len = 0;
    status = U30HOST_GetConfigDescr(camBuf, &len);
    if (status != USB_INT_SUCCESS) { EvtCam_Log("[CAM] GetCfgDescr err %02x\r\n", status); return status; }

    status = Camera_ParseConfig(camBuf, len);
    EvtCam_Log("[CAM] cfg=%d parse=%02x (EP 0x81/0x02/0x82 %s)\r\n",
           camCfgValue, status, status == USB_INT_SUCCESS ? "ok" : "MISSING");
    if (status != USB_INT_SUCCESS) return status;

    /* --- Set Configuration ------------------------------------------- */
    status = U30HOST_SetConfig(camCfgValue);
    EvtCam_Log("[CAM] SetConfig=%02x\r\n", status);
    if (status != USB_INT_SUCCESS) return status;
    mDelaymS(5);

    /* USBSSH_Init() only enables EP1; the command channel needs EP2 too. */
    USBSSH->UEP_TX_EN |= USBSS_EP2_TX_EN;
    USBSSH->UEP_RX_EN |= USBSS_EP2_RX_EN;

    /* --- Identity: strings ------------------------------------------- */
    {
        uint8_t setup[8] = { 0x80, 0x06, 0x00, 0x03, 0x00, 0x00, 0xFF, 0x00 };
        status = Camera_CtrlRead(setup, camBuf, 0xFF);
        if (status == USB_INT_SUCCESS && camBuf[0] >= 4)
            EvtCam_Log("[CAM] LANGID = %02x%02x\r\n", camBuf[3], camBuf[2]);
    }
    if (camStrMfgr && Camera_GetString(camStrMfgr, str, sizeof(str)) == USB_INT_SUCCESS)
        EvtCam_Log("[CAM] Manufacturer: %s\r\n", str);
    if (camStrProduct && Camera_GetString(camStrProduct, str, sizeof(str)) == USB_INT_SUCCESS)
        EvtCam_Log("[CAM] Product: %s\r\n", str);

    /* --- Identity: sensor type (vendor request 0x72) ------------------ */
    {
        uint8_t setup[8] = { 0xC0, 0x72, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00 };
        status = Camera_CtrlRead(setup, camBuf, 2);
        if (status != USB_INT_SUCCESS) { EvtCam_Log("[CAM] sensor-type req err %02x\r\n", status); return status; }
        EvtCam_Log("[CAM] sensor type = 0x%02x (%s)\r\n", camBuf[0],
               camBuf[0] == CAM_SENSOR_IMX636 ? "IMX636" :
               camBuf[0] == CAM_SENSOR_IMX646 ? "IMX646" : "UNKNOWN");
        if (camBuf[0] != CAM_SENSOR_IMX636 && camBuf[0] != CAM_SENSOR_IMX646)
            return USB_INT_DISK_ERR;
    }

    /* --- Identity: serial number (bulk cmd 0x72 on the command channel) */
    {
        memset(cmdBuf, 0, sizeof(cmdBuf));
        cmdBuf[0] = 0x72;
        status = Camera_CmdOut(cmdBuf, 8);
        if (status != USB_INT_SUCCESS) { EvtCam_Log("[CAM] serial cmd out err %02x\r\n", status); return status; }
        l32 = 0;
        status = Camera_CmdIn(cmdBuf, &l32);
        if (status != USB_INT_SUCCESS) { EvtCam_Log("[CAM] serial cmd in err %02x\r\n", status); return status; }
        if (l32 >= 12)
            EvtCam_Log("[CAM] serial = %02X%02X%02X%02X (reply %lu bytes)\r\n",
                   cmdBuf[11], cmdBuf[10], cmdBuf[9], cmdBuf[8], (unsigned long)l32);
        else
            EvtCam_Log("[CAM] serial reply short (%lu bytes)\r\n", (unsigned long)l32);
    }

    EvtCam_Log("[CAM] Phase-1 identity OK (stream burst=%d, cmd burst=%d)\r\n",
           camBurstStream, camBurstCmd);
    return USB_INT_SUCCESS;
}

/*============================================================================
 * Phase 2: register access + full camera init sequence
 *
 * Everything below is a line-by-line transcription of the Rust reference
 * driver open()/update_configuration()/Drop, with the default Configuration
 * (biases as in PROPERTIES, all masks zero, mask_intersection_only=false,
 * enable_external_trigger=true, clock=Internal, rate_limiter=None,
 * enable_output=true). Composite register values were computed from the
 * register!{} bit-field macros at the bottom of the Rust file.
 * Error semantics: Rust `?` = abort on error, `let _ =` = ignore + continue.
 *==========================================================================*/

#define CAM_LEN(t)          (sizeof(t) / sizeof((t)[0]))
#define CAM_DRAIN_MAX       1024        /* EP 0x81 drain safety cap, in packets. Must stay well
                                         * above the camera's backlog (28-31 usual, 36 seen):
                                         * anything left over starts the next stream with old
                                         * timestamps. */
#define CAM_SPIN_DRAIN      2000000UL   /* per-attempt poll budget          */

/* One register write + optional delay-after, mirroring one Rust write row. */
typedef struct {
    uint32_t addr;
    uint32_t value;
    uint32_t delay_us;      /* delay AFTER the write, 0 = none */
} CamRegWrite;

typedef struct {
    uint8_t len;            /* 8 or 12 */
    uint8_t bytes[12];
} CamInfoCmd;

/*********************************************************************
 * @fn      Camera_DelayUs
 * @brief   Microsecond delay built from Delay_Ms/Delay_Us.
 */
static void Camera_DelayUs(uint32_t us)
{
    if (us >= 1000) { Delay_Ms(us / 1000); us %= 1000; }
    if (us) Delay_Us(us);
}

/*********************************************************************
 * @fn      EvtCam_WriteReg
 * @brief   Register write on the command channel (Rust Register::write,
 *          lines ~1373-1403). The reply packet is read and discarded.
 */
uint8_t EvtCam_WriteReg(uint32_t addr, uint32_t val)
{
    uint8_t  tx[20] __attribute__((aligned(4)));
    uint8_t  status;
    uint32_t l32;

    tx[0] = 0x02; tx[1] = 0x01; tx[2] = 0x01; tx[3] = 0x40;
    tx[4] = 0x0C; tx[5] = 0x00; tx[6] = 0x00; tx[7] = 0x00;
    tx[8] = 0x00; tx[9] = 0x00; tx[10] = 0x00; tx[11] = 0x00;
    tx[12] = (uint8_t)(addr);
    tx[13] = (uint8_t)(addr >> 8);
    tx[14] = (uint8_t)(addr >> 16);
    tx[15] = (uint8_t)(addr >> 24);
    tx[16] = (uint8_t)(val);
    tx[17] = (uint8_t)(val >> 8);
    tx[18] = (uint8_t)(val >> 16);
    tx[19] = (uint8_t)(val >> 24);

    status = Camera_CmdOut(tx, sizeof(tx));
    if (status != USB_INT_SUCCESS) return status;
    l32 = 0;
    return Camera_CmdIn(strBuf, &l32);      /* drain reply, content ignored */
}

/*********************************************************************
 * @fn      EvtCam_ReadReg
 * @brief   Register read on the command channel (Rust register! read,
 *          lines ~1449-1488). Reply must be exactly 20 bytes with the
 *          first 16 echoing the request; value = bytes 16..19 LE.
 */
uint8_t EvtCam_ReadReg(uint32_t addr, uint32_t *val)
{
    uint8_t  tx[20] __attribute__((aligned(4)));
    uint8_t  status;
    uint32_t l32;

    tx[0] = 0x02; tx[1] = 0x01; tx[2] = 0x01; tx[3] = 0x00;
    tx[4] = 0x0C; tx[5] = 0x00; tx[6] = 0x00; tx[7] = 0x00;
    tx[8] = 0x00; tx[9] = 0x00; tx[10] = 0x00; tx[11] = 0x00;
    tx[12] = (uint8_t)(addr);
    tx[13] = (uint8_t)(addr >> 8);
    tx[14] = (uint8_t)(addr >> 16);
    tx[15] = (uint8_t)(addr >> 24);
    tx[16] = 0x01; tx[17] = 0x00; tx[18] = 0x00; tx[19] = 0x00;

    status = Camera_CmdOut(tx, sizeof(tx));
    if (status != USB_INT_SUCCESS) return status;
    l32 = 0;
    status = Camera_CmdIn(strBuf, &l32);
    if (status != USB_INT_SUCCESS) return status;
    if (l32 != sizeof(tx)) return CAM_ERR_BAD_REPLY;
    if (memcmp(strBuf, tx, 16) != 0) return CAM_ERR_BAD_REPLY;
    *val = (uint32_t)strBuf[16]
         | ((uint32_t)strBuf[17] << 8)
         | ((uint32_t)strBuf[18] << 16)
         | ((uint32_t)strBuf[19] << 24);
    return USB_INT_SUCCESS;
}

/*********************************************************************
 * @fn      EvtCam_InfoCmd
 * @brief   Raw 8/12-byte info command (Rust request(), lines ~1103-1119):
 *          send on EP 0x02, drain the reply on EP 0x82.
 */
uint8_t EvtCam_InfoCmd(const uint8_t *bytes, uint32_t len)
{
    uint8_t  status;
    uint32_t l32;

    if (len == 0 || len > sizeof(cmdBuf)) return USB_INT_DISK_ERR;
    memset(cmdBuf, 0, sizeof(cmdBuf));
    memcpy(cmdBuf, bytes, len);
    status = Camera_CmdOut(cmdBuf, len);
    if (status != USB_INT_SUCCESS) return status;
    l32 = 0;
    return Camera_CmdIn(strBuf, &l32);      /* drain reply, content ignored */
}

/*********************************************************************
 * @fn      Camera_StreamQuiesce
 * @brief   Quiesce the EP 0x81 RX engine after an abandoned transfer:
 *          disarm the ACK-TP re-trigger, clear stale flags, cycle the
 *          endpoint RX enable. Without this, a data packet the device
 *          delivers after our spin budget expired could be consumed and
 *          ACKed by the controller unaccounted (host keeps seq N while
 *          the device advanced) — after enough abandonments the bulk
 *          sequence numbers desync permanently.
 */
static void Camera_StreamQuiesce(void)
{
    USBSSH->UH_RX_CTRL &= ~UH_RTX_VALID;        /* disarm ACK-TP re-trigger */
    USBSSH->USB_STATUS = USB_ERDY_FLAG;         /* clear any pending ERDY   */
    USBSSH->UEP_RX_EN &= ~USBSS_EP1_RX_EN;      /* quiesce the RX endpoint  */
    USBSSH->UEP_RX_EN |=  USBSS_EP1_RX_EN;
    USBSSH->UH_RX_CTRL &= ~UH_INT_FLAG;
    USBSSH->HOST_RX_NUMP = 0;
}

/*********************************************************************
 * @fn      Camera_StreamTail
 * @brief   Shared timeout tail for the bounded stream reads. First give
 *          a late data packet a short grace window — if the transfer
 *          (partially) completed, account it exactly like the normal
 *          path (seq advances only by ACKed packets, per HOST_RX_NUMP).
 *          Otherwise quiesce the RX engine and report CAM_ERR_TIMEOUT.
 */
#define CAM_STREAM_GRACE    4000    /* grace polls for a late DP (~0.1 ms) */

static uint8_t Camera_StreamTail(uint8_t packets, uint32_t *len, uint32_t *gotPkts)
{
    uint32_t grace = 0, received;

    while (grace++ < CAM_STREAM_GRACE) {
        if (gDeviceConnectstatus == USB_INT_DISCONNECT) return USB_INT_DISCONNECT;
        if ((USBSSH->UH_RX_CTRL & UH_INT_FLAG) || ((USBSSH->HOST_RX_NUMP & 0xFF) == 0)) {
            USBSSH->UH_RX_CTRL &= ~UH_INT_FLAG;
            if ((USBSSH->USB_STATUS & USB_RX_RES_MASK) == RX_RES_ACK) {
                received = packets - (USBSSH->HOST_RX_NUMP & 0xFF);
                if (received) {
                    *len = (uint32_t)(received - 1) * 1024 + (USBSSH->UH_RX_CTRL & 0x7ff);
                    seqStream += received;
                    if (gotPkts) *gotPkts = received;
                    return USB_INT_SUCCESS;
                }
            }
            break;      /* flagged but not an ACK completion: quiesce below */
        }
    }
    Camera_StreamQuiesce();
    return CAM_ERR_TIMEOUT;
}

/*********************************************************************
 * @fn      EvtCam_StreamResync
 * @brief   Endpoint resync for a wedged stream: quiesce the RX engine,
 *          then CLEAR_FEATURE(ENDPOINT_HALT) on EP 0x81 — on USB3 that
 *          resets the data sequence numbers on BOTH sides, so the host
 *          seq counter is reset to 0 as well.
 */
uint8_t EvtCam_StreamResync(void)
{
    uint8_t status;

    Camera_StreamQuiesce();
    seqStream = 0;
    status = U30HOST_ClearEndpStall(0x80 | CAM_EP_STREAM);   /* 0x81 */
    return status;
}

/*********************************************************************
 * @fn      EvtCam_StreamIn
 * @brief   Bounded single-packet bulk-IN on EP 0x81. Modeled on the IN
 *          branch of U30HOST_Issue_Bulk() but with a spin budget so a
 *          NRDY-ing device cannot hang the host. On budget expiry the
 *          shared tail (grace window + quiesce) makes the abandonment
 *          safe. CAM_ERR_TIMEOUT means "no data within the budget".
 */
uint8_t EvtCam_StreamIn(uint8_t *buf, uint32_t *len, uint32_t spinLimit)
{
    uint32_t spin = 0;

    *len = 0;
    if (gDeviceConnectstatus == USB_INT_DISCONNECT) return USB_INT_DISCONNECT;
    seqStream &= 0x1F;

    USBSSH->UH_RX_DMA    = (uint32_t)buf;
    USBSSH->HOST_RX_NUMP = 1;
    USBSSH->UH_RX_CTRL   = ((uint32_t)seqStream << 16) | (1UL << 24) | ((uint32_t)CAM_EP_STREAM << 12);
    USBSSH->UH_RX_CTRL  |= UH_RTX_VALID;                        /* ACK-TP(IN) */

    while (spin++ < spinLimit) {
        if (gDeviceConnectstatus == USB_INT_DISCONNECT) return USB_INT_DISCONNECT;
        if ((USBSSH->UH_RX_CTRL & UH_INT_FLAG) || ((USBSSH->HOST_RX_NUMP & 0xFF) == 0)) {
            USBSSH->UH_RX_CTRL &= ~UH_INT_FLAG;
            if ((USBSSH->USB_STATUS & USB_RX_RES_MASK) == RX_RES_ACK) {
                if (USBSSH->HOST_RX_NUMP & 0xff) {              /* not fully retrieved: retry */
                    USBSSH->UH_RX_CTRL |= UH_RTX_VALID;
                } else {
                    *len = USBSSH->UH_RX_CTRL & 0x7ff;          /* last-packet length */
                    seqStream++;
                    return USB_INT_SUCCESS;
                }
            }
            else if ((USBSSH->USB_STATUS & USB_RX_RES_MASK) == RX_RES_NRDY) {
                /* device not ready: keep polling within the budget */
            }
            else {
                return USB_INT_DISK_ERR;                        /* STALL / FAILED */
            }
        }
        else if (USBSSH->USB_STATUS & USB_ERDY_FLAG) {
            USBSSH->UH_RX_CTRL |= UH_RTX_VALID;
            USBSSH->USB_STATUS = USB_ERDY_FLAG;
        }
    }
    return Camera_StreamTail(1, len, NULL);     /* grace window + quiesce */
}

/*********************************************************************
 * @fn      EvtCam_StreamReadEx
 * @brief   Bounded multi-packet bulk-IN on EP 0x81 with configurable SS
 *          burst (UH_RX_CTRL bits 28:24): up to `packets` 1024-byte
 *          packets in one submission. On full completion
 *          *len = (packets-1)*1024 + last-packet length; on spin-out the
 *          packets received so far are accounted the same way (seq
 *          advanced only by ACKed packets, per the HOST_RX_NUMP
 *          countdown) and the engine is quiesced. gotPkts (may be NULL)
 *          returns the ACKed packet count.
 *
 *          *** PREFER EvtCam_StreamReadSafe() (below): it avoids the bug
 *          described next by issuing single-packet transfers back to back,
 *          never reading a per-packet length out of a multi-packet
 *          submission. Measured on hardware, this bug is what produced
 *          bogus timestamp jumps, TIME_HIGH going backwards and unmatched
 *          event counts downstream; see EvtCam_StreamReadSafe's comment. ***
 *
 *          KNOWN BUG (the development notes, Phase 8; the two fixes tried inside this
 *          function's single multi-packet submission collapsed throughput,
 *          the back-to-back single-packet approach does not): this
 *          length formula assumes every packet before the last was a
 *          full 1024 bytes. When a real motion burst raises the event
 *          rate, a packet in the MIDDLE of a submission can come back
 *          short, and this formula then overcounts *len, reading past the
 *          true end of the DMA-written data into stale leftover bytes
 *          from a previous fill of the same double-buffered slot -
 *          confirmed via faery + direct byte-level re-scan as a recurring
 *          spurious TIME_HIGH-typed word with a fixed 0x8F.. high byte.
 *          Two fix attempts (stop the read early on any short packet;
 *          later, keep this exact retry loop and only sample+sum each
 *          packet's actual length via one extra UH_RX_CTRL read per
 *          packet) were each hardware-tested and BOTH collapsed
 *          throughput to near-zero within seconds of a real motion burst,
 *          confirmed via an isolated A/B test to be caused by the fix
 *          itself, not something else - even though the second attempt
 *          changed NOTHING about control flow or timing versus this exact
 *          function, only adding one register read per packet. That
 *          implicates something about reading UH_RX_CTRL's length field
 *          more than once per submission on this hardware, not the
 *          logic - not yet understood. Do not re-attempt a per-packet-read
 *          fix without discussing an approach first (e.g. reading
 *          UH_RX_DMA's auto-incremented pointer once at completion,
 *          untested, instead of touching UH_RX_CTRL more than once).
 *
 *          burst is hard-clamped to 1 (hardware-verified erratum): any
 *          burst > 1 deterministically hard-resets the whole chip (both
 *          cores reboot), independent of packets or the magnitude of
 *          burst. Reproduced identically for {packets=1,burst=16},
 *          {packets=1,burst=15} and {packets=32,burst=15} - ruling out
 *          both "field too wide" and "burst > packets" as the cause.
 *          Only burst=1 has ever worked, which matches the vendor's own
 *          U30HOST_Issue_Bulk() (udisk.c), which hardcodes BrustNum=1
 *          unconditionally on both TX and RX and never exercises
 *          anything else. This SS host IP's burst field appears to need
 *          DMA burst-chaining setup this driver does not implement; until
 *          that is built, treat burst as fixed at 1. The parameter is
 *          kept (rather than removed) so callers document intent and the
 *          knob is ready if burst-chaining is added later.
 */
uint8_t EvtCam_StreamReadEx(uint8_t *buf, uint8_t packets, uint8_t burst,
                            uint32_t *len, uint32_t *gotPkts, uint32_t spinLimit)
{
    uint32_t spin = 0, received;

    *len = 0;
    if (gotPkts) *gotPkts = 0;
    if (packets == 0) return CAM_ERR_BAD_REPLY;
    (void)burst;
    burst = 1;                          /* see hard-reset erratum note above */
    if (gDeviceConnectstatus == USB_INT_DISCONNECT) return USB_INT_DISCONNECT;
    seqStream &= 0x1F;

    USBSSH->UH_RX_DMA    = (uint32_t)buf;
    USBSSH->HOST_RX_NUMP = packets;
    USBSSH->UH_RX_CTRL   = ((uint32_t)seqStream << 16) | ((uint32_t)burst << 24) | ((uint32_t)CAM_EP_STREAM << 12);
    USBSSH->UH_RX_CTRL  |= UH_RTX_VALID;                        /* ACK-TP(IN) */

    while (spin++ < spinLimit) {
        if (gDeviceConnectstatus == USB_INT_DISCONNECT) return USB_INT_DISCONNECT;
        if ((USBSSH->UH_RX_CTRL & UH_INT_FLAG) || ((USBSSH->HOST_RX_NUMP & 0xFF) == 0)) {
            USBSSH->UH_RX_CTRL &= ~UH_INT_FLAG;
            if ((USBSSH->USB_STATUS & USB_RX_RES_MASK) == RX_RES_ACK) {
                if (USBSSH->HOST_RX_NUMP & 0xff) {              /* not fully retrieved: retry */
                    USBSSH->UH_RX_CTRL |= UH_RTX_VALID;
                } else {
                    *len = (uint32_t)(packets - 1) * 1024 + (USBSSH->UH_RX_CTRL & 0x7ff);
                    seqStream += packets;
                    if (gotPkts) *gotPkts = packets;
                    return USB_INT_SUCCESS;
                }
            }
            else if ((USBSSH->USB_STATUS & USB_RX_RES_MASK) == RX_RES_NRDY) {
                /* device not ready: keep polling within the budget */
            }
            else {
                return USB_INT_DISK_ERR;                        /* STALL / FAILED */
            }
        }
        else if (USBSSH->USB_STATUS & USB_ERDY_FLAG) {
            USBSSH->UH_RX_CTRL |= UH_RTX_VALID;
            USBSSH->USB_STATUS = USB_ERDY_FLAG;
        }
    }
    /* budget exhausted: account for any packets already received, then
     * quiesce so the REST of the submission cannot complete unaccounted
     * (a late DP would otherwise be ACKed while our seq doesn't advance).
     *
     * Unlike every read in the main loop above (each gated on UH_INT_FLAG
     * or HOST_RX_NUMP==0, so the hardware is always in a settled,
     * just-completed state when read), this tail reads HOST_RX_NUMP and
     * UH_RX_CTRL "cold" - whatever spin happened to land on when the
     * budget ran out, possibly mid-update for a packet that is
     * completing right now (NUMP decremented but UH_RX_CTRL's length
     * field not yet latched, or vice versa). Confirm HOST_RX_NUMP has
     * stopped changing before trusting it, so *len is computed from the
     * same settled instant as the received count it is paired with, not
     * a torn snapshot. This tail is reached far more often during quiet
     * periods (more NRDY stalling makes it more likely a request doesn't
     * fully complete within spinLimit) - see the Phase 8 development notes for the
     * corruption this is suspected to cause and why the settle check is
     * hypothesized rather than confirmed. */
    {
        /* Widened from 1000: a genuinely rare, periodic single-word glitch
         * (fixed, repeating values, not random torn-read noise - the Phase 8
         * development notes) survived the first settle-check attempt, recurring at
         * roughly the per-second status-line EvtCam_Log()'s cadence. A
         * polling/busy-wait printf over UART can stall the whole
         * Rec_Record() loop (including USB polling) for over a
         * millisecond - comfortably longer than 1000 iterations of a
         * tight register-poll loop could ride out. Widened substantially
         * as a fast, low-risk experiment: this only makes the tail wait
         * LONGER before trusting its snapshot, never worse. */
        uint32_t settle = 0, r1, r2;
        r1 = packets - (USBSSH->HOST_RX_NUMP & 0xFF);
        do {
            r2 = packets - (USBSSH->HOST_RX_NUMP & 0xFF);
            if (r2 == r1) break;
            r1 = r2;
        } while (++settle < 500000);
        received = r2;
    }
    if (received == 0) return Camera_StreamTail(packets, len, gotPkts);  /* grace + quiesce */
    *len = (received - 1) * 1024 + (USBSSH->UH_RX_CTRL & 0x7ff);
    seqStream += received;
    if (gotPkts) *gotPkts = received;
    Camera_StreamQuiesce();
    return USB_INT_SUCCESS;
}

/*********************************************************************
 * @fn      EvtCam_StreamRead
 * @brief   Bounded multi-packet bulk-IN on EP 0x81, burst=1 (wrapper
 *          around EvtCam_StreamReadEx). See EvtCam_StreamReadEx.
 */
uint8_t EvtCam_StreamRead(uint8_t *buf, uint8_t packets, uint32_t *len, uint32_t spinLimit)
{
    return EvtCam_StreamReadEx(buf, packets, 1, len, NULL, spinLimit);
}

/*********************************************************************
 * @fn      EvtCam_StreamReadSafe
 * @brief   Read up to maxPackets 1024-byte packets as back-to-back
 *          SINGLE-packet transfers into consecutive buffer positions, and
 *          return exactly the bytes received, contiguously.
 *
 *          Why this exists: EvtCam_StreamReadEx's multi-packet submission
 *          derives its length as (packets-1)*1024 + last-packet length. A
 *          packet in the middle that comes back short leaves stale bytes
 *          (from an earlier fill of the buffer) in the gap, and those are
 *          returned as data. They are perfectly valid-looking old EVT3
 *          words, so they show up as timestamps stepping back or jumping by
 *          whole periods, TIME_HIGH going backwards, and event counts that
 *          do not match the sensor's own E014 count. Measured (busy scene,
 *          8-packet submissions): about 7% of the packet boundaries inside
 *          a read were discontinuous, only 92.5% of E014 count checks were
 *          exact and 0.33% of events were unaccounted for; with one packet
 *          per read: 0 timestamp errors and 99.999% exact counts.
 *
 *          Here every transfer's length comes from a single read of
 *          UH_RX_CTRL for a one-packet submission (the same as the single
 *          packet path, which is exact), so no length is ever guessed. A
 *          short packet ends the read (the device has nothing more right
 *          now), so a quiet stream returns promptly instead of waiting for
 *          packets that are not coming.
 *
 *          spinLimit is the TOTAL poll budget for the whole call (same
 *          convention as EvtCam_StreamReadEx: scale it with the packet
 *          count, about 2,000,000 * maxPackets / 32); each packet gets an
 *          equal share. Returns USB_INT_SUCCESS with *len > 0 if at least
 *          one packet arrived, otherwise the failing packet's status
 *          (e.g. CAM_ERR_TIMEOUT). gotPkts (may be NULL) = packets received.
 */
uint8_t EvtCam_StreamReadSafe(uint8_t *buf, uint8_t maxPackets, uint32_t *len,
                              uint32_t *gotPkts, uint32_t spinLimit)
{
    uint32_t total = 0, got = 0, perPacket, l;
    uint8_t status = USB_INT_SUCCESS;

    *len = 0;
    if (gotPkts) *gotPkts = 0;
    if (maxPackets == 0) return CAM_ERR_BAD_REPLY;
    perPacket = spinLimit / maxPackets;
    if (perPacket == 0) perPacket = 1;

    while (got < maxPackets) {
        l = 0;
        status = EvtCam_StreamIn(buf + total, &l, perPacket);
        if (status != USB_INT_SUCCESS) break;
        total += l;
        got++;
        if (l < CAM_MAX_PACK) break;            /* short packet: the device has no more for now */
    }
    *len = total;
    if (gotPkts) *gotPkts = got;
    if (got > 0) return USB_INT_SUCCESS;        /* partial data is good data */
    return status;
}

/*********************************************************************
 * @fn      Camera_RunTable
 * @brief   Execute a table of register writes in order, applying each
 *          row's post-write delay. ignoreErr=0 matches Rust `?` (abort
 *          on first error), ignoreErr=1 matches `let _ =` (log + continue,
 *          first error returned at the end).
 */
static uint8_t Camera_RunTable(const char *label, const CamRegWrite *tab, uint32_t count, uint8_t ignoreErr)
{
    uint32_t i;
    uint8_t  status, firstErr = USB_INT_SUCCESS;

    EvtCam_Log("%s\r\n", label);
    for (i = 0; i < count; i++) {
        status = EvtCam_WriteReg(tab[i].addr, tab[i].value);
        if (status != USB_INT_SUCCESS) {
            EvtCam_Log("%s: row %lu (W 0x%05lX=0x%08lX) err %02x%s\r\n", label,
                   (unsigned long)i, (unsigned long)tab[i].addr,
                   (unsigned long)tab[i].value, status,
                   ignoreErr ? " (ignored)" : "");
            if (!ignoreErr) return status;
            if (firstErr == USB_INT_SUCCESS) firstErr = status;
        }
        Camera_DelayUs(tab[i].delay_us);
    }
    return firstErr;
}

/*********************************************************************
 * @fn      Camera_Verify
 * @brief   Read one register and print it next to its expected value.
 *          The ok/MISMATCH verdict compares under cmpMask (bits that
 *          cannot be read back, e.g. write-only strobes, are masked out).
 *          Never fails: mismatches are warnings, not init errors.
 */
static void Camera_Verify(uint32_t addr, uint32_t expect, uint32_t cmpMask, const char *name)
{
    uint32_t val;
    uint8_t  status = EvtCam_ReadReg(addr, &val);

    if (status != USB_INT_SUCCESS)
        EvtCam_Log("[CAM]   %s 0x%05lX read err %02x\r\n", name, (unsigned long)addr, status);
    else
        EvtCam_Log("[CAM]   %s 0x%05lX = 0x%08lX (expect 0x%08lX)%s\r\n", name,
               (unsigned long)addr, (unsigned long)val, (unsigned long)expect,
               ((val & cmpMask) == (expect & cmpMask)) ? "" : "  MISMATCH");
}

/* ---- Command tables: one row per Rust register write, same order -------- */

/* Handshake info commands (Rust l.303-348), all `?`. */
static const CamInfoCmd camInfoCmds[] = {
    { 8,  { 0x79, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },             /* read release version    */
    { 8,  { 0x7A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },             /* read build date         */
    { 8,  { 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 } },             /* ?                       */
    { 12, { 0x03, 0x00, 0x01, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } }, /* psee,ccam5_imx636 */
    { 8,  { 0x72, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },             /* serial request          */
    { 8,  { 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 } },             /* ?                       */
    { 12, { 0x01, 0x00, 0x01, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } }, /* CCam5 Imx636 camera */
    { 12, { 0x03, 0x00, 0x01, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } }, /* psee,ccam5_imx636 */
};

/* Serial request, repeated after the stream drain (Rust l.797-801). */
static const uint8_t camCmdSerial[8] = { 0x72, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

/* Factory bias read addresses (Rust l.353-366), idac_ctl = bits 7:0. */
static const uint16_t camBiasAddrs[13] = {
    0x1000, 0x1004, 0x100C, 0x1010, 0x1014, 0x1018, 0x101C, 0x1020,
    0x1040, 0x1044, 0x1048, 0x104C, 0x1050,
};

/* issd_evk3_imx636_stop (Rust l.368-398), shared by init + Drop. */
static const CamRegWrite camTabStop[] = {
    { 0x0004, 0xF0005042, 0    },     /* RoiCtrl: td_enable=1, td_roni_n_en=1, rsv_11_32=0x1e000a */
    { 0x002C, 0x0022C324, 0    },     /* Unknown002C */
    { 0x9028, 0x00000002, 1000 },     /* RoCtrl: output_disable=1; then sleep 1ms */
    { 0x9008, 0x00000644, 0    },     /* TimeBaseCtrl: primary=1, rsv_4_32=0x64 */
    { 0xB000, 0x000002F8, 300  },     /* MipiControl; then sleep 300us */
};

/* issd_evk3_imx636_destroy (Rust l.400-428), shared by init + Drop. */
static const CamRegWrite camTabDestroy[] = {
    { 0x0070, 0x00400008, 0   },
    { 0x006C, 0x0EE47114, 500 },      /* then sleep 500us */
    { 0xA00C, 0x00020400, 500 },      /* then sleep 500us */
    { 0xA010, 0x00008068, 200 },      /* then sleep 200us */
    { 0x1104, 0x00000000, 200 },
    { 0xA020, 0x00000050, 200 },
    { 0xA004, 0x000B0500, 200 },
    { 0xA008, 0x00002404, 200 },
    { 0xA000, 0x000B0500, 0   },
    { 0xB044, 0x00000000, 0   },
    { 0xB004, 0x0000000A, 0   },
    { 0xB040, 0x0000000E, 0   },
    { 0xB0C8, 0x00000000, 0   },
    { 0xB040, 0x00000006, 0   },
    { 0xB040, 0x00000004, 0   },
    { 0x0000, 0x4F006442, 0   },
    { 0x0000, 0x0F006442, 0   },
    { 0x00B8, 0x00000401, 0   },
    { 0x00B8, 0x00000400, 0   },
    { 0xB07C, 0x00000000, 0   },
};

/* issd_evk3_imx636_init (Rust l.430-546). */
static const CamRegWrite camTabInit[] = {
    { 0x001C,   0x00000001, 0       },    /* Unknown001C */
    { 0x400004, 0x00000001, 1000000 },    /* Reset = 1; then sleep 1s */
    { 0x400004, 0x00000000, 500000  },    /* Reset = 0; then sleep 500ms */
    { 0xB000,   0x00000158, 1000000 },    /* MipiControl; then sleep 1s */
    { 0xB044,   0x00000000, 300     },    /* then sleep 300us */
    { 0xB004,   0x0000000A, 0       },
    { 0xB040,   0x00000000, 0       },
    { 0xB0C8,   0x00000000, 0       },
    { 0xB040,   0x00000000, 0       },
    { 0xB040,   0x00000000, 0       },
    { 0x0000,   0x4F006442, 0       },
    { 0x0000,   0x0F006442, 0       },
    { 0x00B8,   0x00000400, 0       },
    { 0x00B8,   0x00000400, 0       },
    { 0xB07C,   0x00000000, 0       },
    { 0xB074,   0x00000002, 0       },
    { 0xB078,   0x000000A0, 0       },
    { 0x00C0,   0x00000110, 0       },
    { 0x00C0,   0x00000210, 0       },
    { 0xB120,   0x00000001, 0       },
    { 0xE120,   0x00000000, 0       },
    { 0xB068,   0x00000004, 0       },
    { 0xB07C,   0x00000001, 10      },    /* then sleep 10us */
    { 0xB07C,   0x00000003, 1000    },    /* then sleep 1ms */
    { 0x00B8,   0x00000401, 0       },
    { 0x00B8,   0x00000409, 0       },
    { 0x0000,   0x4F006442, 0       },
    { 0x0000,   0x4F00644A, 0       },
    { 0xB080,   0x00000077, 0       },
    { 0xB084,   0x0000000F, 0       },
    { 0xB088,   0x00000037, 0       },
    { 0xB08C,   0x00000037, 0       },
    { 0xB090,   0x000000DF, 0       },
    { 0xB094,   0x00000057, 0       },
    { 0xB098,   0x00000037, 0       },
    { 0xB09C,   0x00000067, 0       },
    { 0xB0A0,   0x00000037, 0       },
    { 0xB0A4,   0x0000002F, 0       },
    { 0xB0AC,   0x00000028, 0       },
    { 0xB0CC,   0x00000001, 0       },
    { 0xB000,   0x000002F8, 0       },    /* MipiControl */
    { 0xB004,   0x0000008A, 0       },
    { 0xB01C,   0x00000030, 0       },
    { 0xB020,   0x00002000, 0       },    /* MipiPacketSize */
    { 0xB02C,   0x000000FF, 0       },
    { 0xB030,   0x00003E80, 0       },    /* MipiFrameBlanking */
    { 0xB028,   0x00000FA0, 0       },    /* MipiFramePeriod */
    { 0xA000,   0x000B0501, 200     },    /* then sleep 200us */
    { 0xA008,   0x00002405, 200     },
    { 0xA004,   0x000B0501, 200     },
    { 0xA020,   0x00000150, 200     },
    { 0xB040,   0x00000007, 0       },
    { 0xB064,   0x00000006, 0       },
    { 0xB040,   0x0000000F, 100     },    /* then sleep 100us */
    { 0xB004,   0x0000008A, 200     },    /* then sleep 200us */
    { 0xB0C8,   0x00000003, 200     },
    { 0xB044,   0x00000001, 0       },
    { 0xB000,   0x000002F9, 0       },    /* MipiControl */
    { 0x7008,   0x00000001, 0       },
    { 0x7000,   0x00070001, 0       },    /* EdfPipelineControl */
    { 0x8000,   0x0001E085, 0       },
    { 0x9008,   0x00000644, 0       },    /* TimeBaseCtrl: enable=0, primary=1 */
    { 0x0004,   0xF0005042, 0       },    /* RoiCtrl (same as stop) */
    { 0x0018,   0x00000200, 0       },    /* Spare0 */
    { 0x1014,   0x11A1504D, 0       },    /* BiasDiff: idac=0x4D, vdac=0x50 */
    { 0x9004,   0x00000000, 1000    },    /* RoFsmCtrl; then sleep 1ms */
    { 0x9000,   0x00000200, 0       },    /* ReadoutCtrl */
};

/* Thermometer ADC init + thermometer init + start (Rust l.548-612). */
static const CamRegWrite camTabAdc[] = {
    { 0x004C, 0x00007641, 0   },    /* AdcControl: adc_en=1, clk=0, rsv_3_32=0xEC8 */
    { 0x004C, 0x00007643, 0   },    /* AdcControl: adc_en=1, clk=1 */
    { 0x0054, 0x00000042, 100 },    /* AdcMiscCtrl: buf_cal_en=1, rsv_2_10=0x210&0xFF=0x10
                                     * (field is bits 2..10 -> register! masks it); sleep 100us */
    { 0x005C, 0x00200082, 0   },    /* TempCtrl: cal=0, buf_en=1, rsv_2_32=0x80020 */
    { 0x005C, 0x00200083, 100 },    /* TempCtrl: cal=1, buf_en=1; then sleep 100us */
    { 0x004C, 0x00007641, 0   },    /* AdcControl: clk=0 */
    { 0x004C, 0x00007643, 0   },    /* AdcControl: clk=1 (start thermometer) */
    { 0x0054, 0x00001212, 0   },    /* AdcMiscCtrl: buf_cal_en=1, rsv_2_10=0x84, temp=1 */
};

/* Illuminometer + LIFO (Rust l.614-650). */
static const CamRegWrite camTabIllum[] = {
    { 0x0074, 0x00000002, 10 },     /* IphMirrCtrl: amp_en=1; then sleep 10us */
    { 0x0074, 0x00000003, 20 },     /* IphMirrCtrl: en=1, amp_en=1; then sleep 20us */
    { 0x000C, 0x00000001, 5  },     /* LifoCtrl: lifo_en=1; then sleep 5us */
    { 0x000C, 0x00000003, 0  },     /* LifoCtrl: +out_en */
    { 0x000C, 0x00000007, 0  },     /* LifoCtrl: +cnt_en */
};

/* Anti-flicker bypass (Rust l.652-663). */
static const CamRegWrite camTabAfk[] = {
    { 0xC008, 0x00089C0F, 0 },      /* AfkPeriod: min=15, max=156, inv_duty=8 */
    { 0xC000, 0x00000005, 0 },      /* AfkPipelineControl: bypass */
};

/* STC / TRAIL / burst-pipeline bypass (Rust l.665-703). */
static const CamRegWrite camTabStc[] = {
    { 0xD00C, 0x0000022D, 0 },      /* StcTimestamping: prescaler=13, mult=1, rsv_9_16=1 */
    { 0xD004, 0x01000B90, 0 },      /* StcParam: threshold=1480, disable_cut_trail=1 */
    { 0xD008, 0x00030D40, 0 },      /* TrailParam: threshold=100000 */
    { 0xD0C0, 0x0A118004, 0 },      /* BurstPipelineInvalidation: wait=4, timeout=280, rsv=10 */
    { 0xD0C4, 0x00000000, 0 },      /* BurstPipelineInitialization */
    { 0xD000, 0x00000005, 0 },      /* BurstPipelineControl: bypass */
};

/* ERC prologue/epilogue (Rust l.705-782). The two counted LUT loops
 * between them (unconditional in Rust and here - only the four register
 * writes below actually differ between rate_limiter=Some/None) run in
 * code. gCamErcMaxEvents != 0 selects the ERC-on set at runtime (the
 * off set matches the original, hardware-verified "erc off" sequence
 * from Phase 2 byte-for-byte; enabled adds ErcReferencePeriod (0x6008)
 * and ErcTdTargetEventRate (0x600C), which Rust only ever writes in the
 * Some(rate_limiter) branch - never written (left at power-on default)
 * when disabled, matching the reference driver exactly. */
/* Both ERC variants are always built; EvtCam_InitSequence() picks at RUNTIME:
 * gCamErcMaxEvents == 0 -> ERC off (no rate limit), else ERC on with that
 * target. (Was a compile-time CAM_ERC_ENABLE switch.) */
/* NOT const, unlike camTabBiases above: the 0x600C row is patched from
 * gCamErcMaxEvents (evt3_camera.h) right before each
 * EvtCam_InitSequence() run, via Camera_RefreshRateLimit() below - see
 * MBOX_OP_SET_RATE_LIMIT's own comment for why this one only takes
 * effect on the next restart rather than live. */
static CamRegWrite camTabErcPreOn[] = {
    { 0x6000, 0x00155400, 0 },                                   /* ErcReserved6000 */
    { 0x6004, 0x00000001, 0 },                                   /* ErcInDropRateControl: enable=1 */
    { 0x6008, (CAM_ERC_REFERENCE_US) & 0x3FF, 0 },                /* ErcReferencePeriod (10-bit) */
    { 0x600C, 0 /* placeholder - overwritten from gCamErcMaxEvents before each init */, 0 },               /* ErcTdTargetEventRate (22-bit) */
    { 0x6028, 0x00000003, 0 },                                   /* ErcControl: enable=1, rsv_1_32=1 */
    { 0x602C, 0x00000001, 0 },                                   /* ErcReserved602C: select LUT @0x6800 */
};

static void Camera_RefreshRateLimit(void)
{
    uint32_t i;
    for (i = 0; i < CAM_LEN(camTabErcPreOn); i++) {
        if (camTabErcPreOn[i].addr == 0x600C) {
            camTabErcPreOn[i].value = gCamErcMaxEvents & 0x3FFFFFUL;
            break;
        }
    }
}
static const CamRegWrite camTabErcPostOn[] = {
    { 0x6050, 0x00000001, 0 },      /* ErcTDroppingControl: enable=1 (rate_limiter.is_some()) */
    { 0x6060, 0x00000000, 0 },      /* ErcHDroppingControl: enable=0 (Rust leaves this off too) */
    { 0x6070, 0x00000000, 0 },      /* ErcVDroppingControl: enable=0 (Rust leaves this off too) */
    { 0x6000, 0x00155401, 0 },      /* ErcReserved6000 */
    { 0x7004, 0x0000C5FF, 0 },      /* EdfReserved7004: rsv=0x1FF, ext_trigger=1, rsv_11_32=0x18 */
};
static const CamRegWrite camTabErcPreOff[] = {
    { 0x6000, 0x00155400, 0 },      /* ErcReserved6000 */
    { 0x6004, 0x00000000, 0 },      /* ErcInDropRateControl: enable=0 */
    { 0x6028, 0x00000002, 0 },      /* ErcControl: enable=0, rsv_1_32=1 */
    { 0x602C, 0x00000001, 0 },      /* ErcReserved602C: select LUT @0x6800 */
};
static const CamRegWrite camTabErcPostOff[] = {
    { 0x6050, 0x00000000, 0 },      /* ErcTDroppingControl: enable=0 */
    { 0x6060, 0x00000000, 0 },      /* ErcHDroppingControl: enable=0 */
    { 0x6070, 0x00000000, 0 },      /* ErcVDroppingControl: enable=0 */
    { 0x6000, 0x00155401, 0 },      /* ErcReserved6000 */
    { 0x7004, 0x0000C5FF, 0 },      /* EdfReserved7004: rsv=0x1FF, ext_trigger=1, rsv_11_32=0x18 */
};

/* update_configuration biases (Rust l.1163-1232): update_bias! with
 * vdac_ctl=0 -> 0x11A10000 | idac. Values = default_configuration.biases
 * (Rust l.138-152), except the four rate-relevant biases below, which
 * pull from gCamBiasDiffOn/Diff/DiffOff/Refr (evt3_camera.h,
 * set by the application (no driver defaults; start at 0) and settable at runtime via
 * MBOX_OP_SET_BIASES) - NOT const, since Camera_RefreshTunableBiases()
 * below patches these four rows' .value from the current globals right
 * before every EvtCam_InitSequence() run, so a runtime change survives
 * a restart instead of reverting to the compiled-in default. */
static CamRegWrite camTabBiases[] = {
    { 0x1000, 0x11A1007C, 0 },                     /* BiasPr         = 0x7C */
    { 0x1004, 0x11A10053, 0 },                     /* BiasFo         = 0x53 */
    { 0x100C, 0x11A10000, 0 },                     /* BiasHpf        = 0x00 */
    { 0x1010, 0x11A10000 | 0, 0 },  /* BiasDiffOn (tunable)  */
    { 0x1014, 0x11A10000 | 0, 0 },     /* BiasDiff (tunable)    */
    { 0x1018, 0x11A10000 | 0, 0 }, /* BiasDiffOff (tunable) */
    { 0x101C, 0x11A1005B, 0 },                     /* BiasInv        = 0x5B */
    { 0x1020, 0x11A10000 | 0, 0 },     /* BiasRefr (tunable)    */
    { 0x1040, 0x11A1008C, 0 },                     /* BiasReqpuy     = 0x8C */
    { 0x1044, 0x11A1007C, 0 },                     /* BiasReqpux     = 0x7C */
    { 0x1048, 0x11A10094, 0 },                     /* BiasSendreqpdy = 0x94 */
    { 0x104C, 0x11A10074, 0 },                     /* BiasUnknown1   = 0x74 */
    { 0x1050, 0x11A10051, 0 },                     /* BiasUnknown2   = 0x51 */
};

/* Patches camTabBiases' 4 tunable rows by register address (not index -
 * robust against the table above being reordered later) from the
 * current gCamBiasDiffOn/Diff/DiffOff/Refr globals. Called right
 * before Camera_RunTable() runs this table in EvtCam_InitSequence(). */
static void Camera_RefreshTunableBiases(void)
{
    uint32_t i;
    for (i = 0; i < CAM_LEN(camTabBiases); i++) {
        switch (camTabBiases[i].addr) {
            case 0x1010: camTabBiases[i].value = 0x11A10000UL | gCamBiasDiffOn;  break;
            case 0x1014: camTabBiases[i].value = 0x11A10000UL | gCamBiasDiff;    break;
            case 0x1018: camTabBiases[i].value = 0x11A10000UL | gCamBiasDiffOff; break;
            case 0x1020: camTabBiases[i].value = 0x11A10000UL | gCamBiasRefr;    break;
            default: break;
        }
    }
}

/* issd_evk3_imx636_start (Rust l.804-879): enable_output=true,
 * clock=Internal, mask_intersection_only=false. */
static const CamRegWrite camTabStart[] = {
    { 0xB000, 0x000002F9, 0 },      /* MipiControl */
    { 0x9028, 0x00000000, 0 },      /* RoCtrl: output_disable=0 */
    { 0x9008, 0x00000645, 0 },      /* TimeBaseCtrl: enable=1, primary=1 */
    { 0x002C, 0x0022C724, 0 },      /* Unknown002C */
    { 0x0004, 0xF0005442, 0 },      /* RoiCtrl: td_enable=1, roni_n_en=1, td_rstn=1 */
};

/* Rust Drop pre-stop writes (l.1010-1035), all `let _ =`. */
static const CamRegWrite camTabShutdown[] = {
    { 0x000C, 0x00000000, 0 },      /* LifoCtrl: all off */
    { 0x0074, 0x00000000, 0 },      /* IphMirrCtrl: all off */
    { 0x005C, 0x00200083, 0 },      /* TempCtrl: cal=1, buf_en=1 */
    { 0x004C, 0x00007640, 0 },      /* AdcControl: all off, rsv_3_32=0xEC8 */
};

/* Abort-on-error single write with log, for the counted loops below
 * (Rust `?` semantics). */
#define CAM_WR(a, v) do { \
        status = EvtCam_WriteReg((a), (v)); \
        if (status != USB_INT_SUCCESS) { \
            EvtCam_Log("[CAM] init: W 0x%05lX=0x%08lX err %02x\r\n", \
                   (unsigned long)(a), (unsigned long)(v), status); \
            return status; \
        } \
    } while (0)

/*********************************************************************
 * @fn      Camera_DrainStreamEx
 * @brief   Drain stale event data from EP 0x81 (Rust l.783-796: read
 *          until the device stops sending; a timeout ends the drain -
 *          this is the only real end condition, maxPackets is just a
 *          safety cap). Called once per EvtCam_InitSequence() (via
 *          Camera_DrainStream, the wrapper below), which now
 *          runs on every 's' (development notes, Phase 7/6 - re-running the full
 *          init, not a lightweight restart, turned out to be the correct
 *          fix once it became clear the sensor's own timestamp counter
 *          is free-running and only a full stop->destroy->init actually
 *          resets it), so only a small, bounded backlog is ever expected
 *          here in practice.
 */
static uint8_t Camera_DrainStreamEx(uint32_t maxPackets)
{
    uint32_t i, len = 0, total = 0;
    uint8_t  status;

    for (i = 0; i < maxPackets; i++) {
        status = EvtCam_StreamIn(strBuf, &len, CAM_SPIN_DRAIN);
        if (status == CAM_ERR_TIMEOUT) break;       /* nothing left: normal end */
        if (status != USB_INT_SUCCESS) return status;
        if (len == 0) break;
        total += len;
        if ((i % 4000) == 3999) {
            EvtCam_Log("[CAM] drain: %lu bytes so far (%lu packets)...\r\n",
                   (unsigned long)total, (unsigned long)(i + 1));
        }
    }
    EvtCam_Log("[CAM] drained %lu bytes from EP 0x81 (%lu packets)\r\n",
           (unsigned long)total, (unsigned long)i);
    return USB_INT_SUCCESS;
}

static uint8_t Camera_DrainStream(void)
{
    return Camera_DrainStreamEx(CAM_DRAIN_MAX);
}

/*********************************************************************
 * @fn      EvtCam_InitSequence
 * @brief   Full init, transcribed from Rust open() (l.303-802) with the
 *          default configuration. USB_INT_SUCCESS on success.
 */
uint8_t EvtCam_InitSequence(void)
{
    uint8_t  status;
    uint32_t i, val;

    /* --- Handshake info commands (Rust l.303-348) -------------------- */
    EvtCam_Log("[CAM] init: handshake\r\n");
    for (i = 0; i < CAM_LEN(camInfoCmds); i++) {
        status = EvtCam_InfoCmd(camInfoCmds[i].bytes, camInfoCmds[i].len);
        if (status != USB_INT_SUCCESS) {
            EvtCam_Log("[CAM] init: handshake cmd %lu err %02x\r\n", (unsigned long)i, status);
            return status;
        }
    }

    /* --- Factory bias reads (Rust l.350-366) -------------------------- */
    EvtCam_Log("[CAM] init: factory biases\r\n");
    for (i = 0; i < CAM_LEN(camBiasAddrs); i++) {
        status = EvtCam_ReadReg(camBiasAddrs[i], &val);
        if (status != USB_INT_SUCCESS) {
            EvtCam_Log("[CAM] init: factory bias read 0x%04lX err %02x\r\n",
                   (unsigned long)camBiasAddrs[i], status);
            return status;
        }
        EvtCam_Log("[CAM]   bias 0x%04lX idac=0x%02lX (raw 0x%08lX)\r\n",
               (unsigned long)camBiasAddrs[i], (unsigned long)(val & 0xFF), (unsigned long)val);
    }

    /* --- stop + destroy + init (Rust l.368-546) ----------------------- */
    status = Camera_RunTable("[CAM] init: stop", camTabStop, CAM_LEN(camTabStop), 0);
    if (status != USB_INT_SUCCESS) return status;
    status = Camera_RunTable("[CAM] init: destroy", camTabDestroy, CAM_LEN(camTabDestroy), 0);
    if (status != USB_INT_SUCCESS) return status;
    status = Camera_RunTable("[CAM] init: init", camTabInit, CAM_LEN(camTabInit), 0);
    if (status != USB_INT_SUCCESS) return status;

    /* --- thermometer/ADC, illuminometer+LIFO, AFK, STC (l.548-703) ---- */
    status = Camera_RunTable("[CAM] init: thermometer/adc", camTabAdc, CAM_LEN(camTabAdc), 0);
    if (status != USB_INT_SUCCESS) return status;
    status = Camera_RunTable("[CAM] init: illuminometer+lifo", camTabIllum, CAM_LEN(camTabIllum), 0);
    if (status != USB_INT_SUCCESS) return status;
    status = Camera_RunTable("[CAM] init: afk bypass", camTabAfk, CAM_LEN(camTabAfk), 0);
    if (status != USB_INT_SUCCESS) return status;
    status = Camera_RunTable("[CAM] init: stc/trail bypass", camTabStc, CAM_LEN(camTabStc), 0);
    if (status != USB_INT_SUCCESS) return status;

    /* --- ERC off (Rust l.705-782) ------------------------------------- */
    const CamRegWrite *ercPre = camTabErcPreOff, *ercPost = camTabErcPostOff;
    uint32_t ercPreN = CAM_LEN(camTabErcPreOff), ercPostN = CAM_LEN(camTabErcPostOff);
    if (gCamErcMaxEvents != 0) {
        Camera_RefreshRateLimit();
        ercPre = camTabErcPreOn;   ercPreN = CAM_LEN(camTabErcPreOn);
        ercPost = camTabErcPostOn; ercPostN = CAM_LEN(camTabErcPostOn);
        EvtCam_Log("[CAM] init: erc on (~%lu ev/s cap, %luus period)\r\n",
               (unsigned long)((uint64_t)gCamErcMaxEvents * 1000000UL / CAM_ERC_REFERENCE_US),
               (unsigned long)CAM_ERC_REFERENCE_US);
    } else {
        EvtCam_Log("[CAM] init: erc off (no rate limit)\r\n");
    }
    status = Camera_RunTable("[CAM] init: erc (pre)", ercPre, ercPreN, 0);
    if (status != USB_INT_SUCCESS) return status;
    for (i = 0; i < 230; i++)                             /* ErcReserved6800 LUT */
        CAM_WR(0x6800 + i * 4, 0x08080808);
    CAM_WR(0x602C, 0x00000002);                           /* ErcReserved602C: select LUT @0x6400 */
    for (i = 0; i < 256; i++)                             /* TDropLut */
        CAM_WR(0x6400 + i * 4, ((2 * i + 1) << 16) | (2 * i));
    status = Camera_RunTable("[CAM] init: erc (post)", ercPost, ercPostN, 0);
    if (status != USB_INT_SUCCESS) return status;

    /* --- Drain stale stream data (Rust l.783-796) --------------------- */
    EvtCam_Log("[CAM] init: drain EP 0x81\r\n");
    status = Camera_DrainStream();
    if (status != USB_INT_SUCCESS) {
        EvtCam_Log("[CAM] init: drain err %02x\r\n", status);
        return status;
    }

    /* --- Serial request again (Rust l.797-801) ------------------------ */
    status = EvtCam_InfoCmd(camCmdSerial, sizeof(camCmdSerial));
    if (status != USB_INT_SUCCESS) {
        EvtCam_Log("[CAM] init: serial cmd err %02x\r\n", status);
        return status;
    }

    /* --- update_configuration(handle, None, default) (Rust l.802,
     *     body l.1145-1346; previous=None -> biases+masks always written,
     *     the enable_output/RoCtrl branch is NOT taken) ----------------- */
    Camera_RefreshTunableBiases();
    status = Camera_RunTable("[CAM] init: update_cfg biases", camTabBiases, CAM_LEN(camTabBiases), 0);
    if (status != USB_INT_SUCCESS) return status;
    /* x_mask (all zero): 40 writes to TdRoiX (Rust l.1242-1253) */
    for (i = 0; i < 40; i++)
        CAM_WR(0x2000 + i * 4, 0x00000000);
    /* y_mask (all zero): 23 writes to TdRoiY; the last one (i=22) carries
     * the all-ones tail word 0x00FF0000 (Rust l.1254-1287) */
    for (i = 0; i < 23; i++)
        CAM_WR(0x4000 + i * 4, (i == 22) ? 0x00FF0000UL : 0x00000000UL);
    /* RoiCtrl shadow trigger, td_rstn = previous.is_some() = 0 (l.1288-1298) */
    CAM_WR(0x0004, 0xF0005062);
    /* digital pixel mask (all zero -> all entries disabled): 64 writes
     * to DigitalMask (Rust l.1300-1344) */
    for (i = 0; i < 64; i++)
        CAM_WR(0x9100 + i * 4, 0x00000000);

    /* --- Verification readbacks (bring-up aid, not in the Rust code) --- */
    EvtCam_Log("[CAM] init: verify\r\n");
    Camera_Verify(0xB020, 0x00002000, 0xFFFFFFFFUL, "MipiPacketSize");
    Camera_Verify(0xB028, 0x00000FA0, 0xFFFFFFFFUL, "MipiFramePeriod");
    Camera_Verify(0xB030, 0x00003E80, 0xFFFFFFFFUL, "MipiFrameBlanking");
    /* BiasDiff: update_configuration rewrote it with vdac_ctl=0 and the
     * application's gCamBiasDiff (the init-phase 0x11A1504D is overwritten).
     * Bit 28 ("single") is a write-only strobe that reads back 0, so it is
     * masked out of the comparison. */
    Camera_Verify(0x1014, 0x11A10000UL | gCamBiasDiff, 0xEFFFFFFFUL, "BiasDiff");
    Camera_Verify(0x9008, 0x00000644, 0xFFFFFFFFUL, "TimeBaseCtrl");  /* before stream start */

    EvtCam_Log("[CAM] init: done\r\n");
    return USB_INT_SUCCESS;
}

/*********************************************************************
 * @fn      EvtCam_StartStream
 * @brief   The 5 streaming-start registers, in order (Rust l.804-879).
 */
uint8_t EvtCam_StartStream(void)
{
    return Camera_RunTable("[CAM] start stream", camTabStart, CAM_LEN(camTabStart), 0);
}

/*********************************************************************
 * @fn      EvtCam_StopStream
 * @brief   Best-effort shutdown = Rust Drop impl (l.1008-1099):
 *          lifo/iph/temp/adc off, then the stop + destroy sequences.
 *          Every write is `let _ =` in Rust, so errors are logged and
 *          ignored here too.
 */
void EvtCam_StopStream(void)
{
    Camera_RunTable("[CAM] stop: lifo/iph/temp/adc", camTabShutdown, CAM_LEN(camTabShutdown), 1);
    Camera_RunTable("[CAM] stop: stop-seq", camTabStop, CAM_LEN(camTabStop), 1);
    Camera_RunTable("[CAM] stop: destroy-seq", camTabDestroy, CAM_LEN(camTabDestroy), 1);
}

/* See evt3_camera.h - runtime-adjustable mirrors of the CAM_BIAS and
 * ERC rate limit. NO defaults live in the driver: these start at 0 and the
 * application MUST set them (before EvtCam_InitSequence()). camTabBiases/camTabErcPre
 * above refresh their tunable rows from these right before each
 * EvtCam_InitSequence() run. */
volatile uint8_t  gCamBiasDiffOn    = 0;
volatile uint8_t  gCamBiasDiff      = 0;
volatile uint8_t  gCamBiasDiffOff   = 0;
volatile uint8_t  gCamBiasRefr      = 0;
volatile uint32_t gCamErcMaxEvents  = 0;

/*********************************************************************
 * @fn      EvtCam_SetBiasesLive
 * @brief   Write new bias values directly to the sensor right now (the
 *          reference driver's live-update mechanism), and update the
 *          tunable mirrors above so a later restart keeps the change.
 */
uint8_t EvtCam_SetBiasesLive(uint8_t diffOn, uint8_t diff, uint8_t diffOff, uint8_t refr)
{
    uint8_t status;

    status = EvtCam_WriteReg(0x1010, 0x11A10000UL | diffOn);
    if (status != USB_INT_SUCCESS) return status;
    status = EvtCam_WriteReg(0x1014, 0x11A10000UL | diff);
    if (status != USB_INT_SUCCESS) return status;
    status = EvtCam_WriteReg(0x1018, 0x11A10000UL | diffOff);
    if (status != USB_INT_SUCCESS) return status;
    status = EvtCam_WriteReg(0x1020, 0x11A10000UL | refr);
    if (status != USB_INT_SUCCESS) return status;

    gCamBiasDiffOn = diffOn;
    gCamBiasDiff = diff;
    gCamBiasDiffOff = diffOff;
    gCamBiasRefr = refr;
    return USB_INT_SUCCESS;
}

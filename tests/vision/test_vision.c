#include "Vision.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
        return 0; \
    } \
} while (0)

static USART_TypeDef uartRegisters;
UART_HandleTypeDef huart3 = { &uartRegisters };
static uint32_t tick;

uint32_t HAL_GetTick(void)
{
    return tick;
}

void Vision_TestClearUartFlags(UART_HandleTypeDef *uart)
{
    uart->Instance->SR = 0U;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart,
                                    const uint8_t *data, uint16_t size,
                                    uint32_t timeout)
{
    (void)uart;
    (void)data;
    (void)size;
    (void)timeout;
    return HAL_OK;
}

static void Reset(void)
{
    tick = 0U;
    uartRegisters.SR = 0U;
    uartRegisters.DR = 0U;
    Vision_Init();
}

static void Text(const char *text)
{
    while (*text != '\0') {
        Vision_ReceiveByte((uint8_t)*text++);
    }
}

static void LegacyV(uint8_t tag, uint8_t color, uint8_t circle)
{
    Vision_ReceiveByte('V');
    Vision_ReceiveByte(tag);
    Vision_ReceiveByte(color);
    Vision_ReceiveByte(circle);
}

static void LegacyAA(uint8_t command, const uint8_t *payload, uint8_t length,
                     uint8_t corruptChecksum)
{
    uint8_t sum = (uint8_t)(command + length);

    Vision_ReceiveByte(VIS_HEAD1);
    Vision_ReceiveByte(VIS_HEAD2);
    Vision_ReceiveByte(command);
    Vision_ReceiveByte(length);
    for (uint8_t index = 0U; index < length; index++) {
        Vision_ReceiveByte(payload[index]);
        sum = (uint8_t)(sum + payload[index]);
    }
    Vision_ReceiveByte((uint8_t)(sum + corruptChecksum));
}

static int Target(uint8_t target, Vision_Status_t status)
{
    CHECK(Vision_GetTarget() == target);
    CHECK(Vision_GetStatus() == status);
    CHECK(Vision_GetResult()->circle == target);
    CHECK(Vision_IsAligned() == (target != 0U));
    return 1;
}

static int ConfirmedText(void)
{
    Text("TAG=1;COLOR=Y;ALIGN=1\n");
    CHECK(Target(5U, VISION_TARGET_VALID));
    CHECK(Vision_IsNew() == 1U);
    CHECK(Vision_IsNew() == 0U);
    CHECK(Vision_GetResult()->tag == VIS_TAG_RIGHT);
    return 1;
}

static int OptionalAlign(void)
{
    Text("TAG=0;COLOR=Y\n");
    return Target(2U, VISION_TARGET_VALID);
}

static int ReorderedFields(void)
{
    Text("\tCOLOR = b ; ALIGN = 1;\tTAG=0;\r\n");
    return Target(1U, VISION_TARGET_VALID);
}

static int NoTargetAtStartup(void)
{
    CHECK(Target(0U, VISION_TARGET_NONE));
    CHECK(Vision_GetResult()->found == 0U);
    CHECK(Vision_IsTimeout(VIS_TARGET_TIMEOUT_MS) == 1U);
    return 1;
}

static int IllegalTag(void)
{
    Text("TAG=2;COLOR=R;ALIGN=1\n");
    CHECK(Target(0U, VISION_TARGET_INVALID));
    Text("TAG=-2;COLOR=R;ALIGN=1\n");
    return Target(0U, VISION_TARGET_INVALID);
}

static int IllegalColor(void)
{
    Text("TAG=1;COLOR=G;ALIGN=1\n");
    return Target(0U, VISION_TARGET_INVALID);
}

static int IllegalAlign(void)
{
    Text("TAG=1;COLOR=B;ALIGN=2\n");
    CHECK(Target(0U, VISION_TARGET_INVALID));
    Text("TAG=1;COLOR=B;ALIGN=10\n");
    return Target(0U, VISION_TARGET_INVALID);
}

static int MissingFields(void)
{
    Text("TAG=0;ALIGN=1\n");
    CHECK(Target(0U, VISION_TARGET_INVALID));
    Text("COLOR=R;ALIGN=1\n");
    return Target(0U, VISION_TARGET_INVALID);
}

static int UndocumentedField(void)
{
    Text("SIDE=L;TAG=0;COLOR=B;ALIGN=1\n");
    return Target(0U, VISION_TARGET_INVALID);
}

static int DuplicateFields(void)
{
    Text("TAG=0;COLOR=B;TAG=1\n");
    CHECK(Target(0U, VISION_TARGET_INVALID));
    Text("TAG=0;COLOR=B;ALIGN=0;ALIGN=1\n");
    return Target(0U, VISION_TARGET_INVALID);
}

static int LongestValidText(void)
{
    const char prefix[] = "TAG=1;COLOR=B;ALIGN=1";
    char line[VIS_REPORT_MAX_LEN + 2U];

    memset(line, ' ', VIS_REPORT_MAX_LEN);
    memcpy(line, prefix, sizeof(prefix) - 1U);
    line[VIS_REPORT_MAX_LEN] = '\n';
    line[VIS_REPORT_MAX_LEN + 1U] = '\0';
    Text(line);
    return Target(4U, VISION_TARGET_VALID);
}

static int OversizedText(void)
{
    const char prefix[] = "TAG=1;COLOR=B;ALIGN=1";

    Text(prefix);
    for (size_t position = sizeof(prefix) - 1U;
         position <= VIS_REPORT_MAX_LEN; position++) {
        Vision_ReceiveByte(' ');
    }
    /* A syntactically valid suffix belongs to the same rejected line. */
    Text("TAG=0;COLOR=Y\n");
    CHECK(Target(0U, VISION_TARGET_INVALID));
    CHECK(Vision_IsNew() == 0U);
    Text("TAG=0;COLOR=B\n");
    return Target(1U, VISION_TARGET_VALID);
}

static int TruncatedText(void)
{
    Text("TAG=0;CO");
    tick += VIS_FRAME_GAP_MS + 1U;
    Text("TAG=1;COLOR=R\n");
    return Target(6U, VISION_TARGET_VALID);
}

static int TruncatedBinary(void)
{
    const uint8_t payload[] = { 42U, VIS_COLOR_BLUE, 4U };

    Vision_ReceiveByte(VIS_HEAD1);
    Vision_ReceiveByte(VIS_HEAD2);
    Vision_ReceiveByte(VIS_CMD_RESULT);
    Vision_ReceiveByte(3U);
    Vision_ReceiveByte(42U);
    tick += VIS_FRAME_GAP_MS + 1U;
    LegacyAA(VIS_CMD_RESULT, payload, sizeof(payload), 0U);
    CHECK(Target(4U, VISION_TARGET_VALID));

    Vision_ReceiveByte('V');
    Vision_ReceiveByte(42U);
    tick += VIS_FRAME_GAP_MS + 1U;
    Text("TAG=0;COLOR=B\n");
    return Target(1U, VISION_TARGET_VALID);
}

static int ValidLegacyV(void)
{
    LegacyV(42U, VIS_COLOR_RED, 3U);
    return Target(3U, VISION_TARGET_VALID);
}

static int IllegalLegacyColor(void)
{
    const uint8_t payload[] = { 42U, 255U, 4U };

    Text("TAG=1;COLOR=Y\n");
    LegacyV(42U, 255U, 4U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    CHECK(Vision_IsNew() == 0U);
    LegacyAA(VIS_CMD_RESULT, payload, sizeof(payload), 0U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    LegacyV(42U, VIS_COLOR_NONE, 4U);
    return Target(0U, VISION_TARGET_INVALID);
}

static int LegacyCircle(void)
{
    LegacyV(42U, VIS_COLOR_YELLOW, 7U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    LegacyV(42U, VIS_COLOR_NONE, 0U);
    return Target(0U, VISION_TARGET_NONE);
}

static int ValidLegacyAA(void)
{
    const uint8_t payload[] = { 42U, VIS_COLOR_YELLOW, 5U };

    LegacyAA(VIS_CMD_RESULT, payload, sizeof(payload), 0U);
    return Target(5U, VISION_TARGET_VALID);
}

static int InvalidBinaryChecksum(void)
{
    const uint8_t payload[] = { 42U, VIS_COLOR_YELLOW, 5U };

    LegacyAA(VIS_CMD_RESULT, payload, sizeof(payload), 1U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    LegacyAA(VIS_CMD_RESULT + 1U, payload, sizeof(payload), 0U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    LegacyAA(VIS_CMD_RESULT, payload, sizeof(payload), 0U);
    return Target(5U, VISION_TARGET_VALID);
}

static int InvalidBinaryLength(void)
{
    const uint8_t payload[] = { 42U, VIS_COLOR_YELLOW, 5U, 0U };

    LegacyAA(VIS_CMD_RESULT, payload, 2U, 0U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    LegacyAA(VIS_CMD_RESULT, payload, sizeof(payload), 0U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    /* The bytes of a wrong-length frame cannot be interpreted as text. */
    const uint8_t fakeText[] = "TAG=1;COLOR=B\n";
    LegacyAA(VIS_CMD_RESULT, fakeText, sizeof(fakeText) - 1U, 0U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    LegacyAA(VIS_CMD_RESULT, payload, 3U, 0U);
    return Target(5U, VISION_TARGET_VALID);
}

static int ExpiredTarget(void)
{
    tick = UINT32_MAX - VIS_TARGET_TIMEOUT_MS / 2U;
    Text("TAG=1;COLOR=Y\n");
    CHECK(Target(5U, VISION_TARGET_VALID));
    tick += VIS_TARGET_TIMEOUT_MS - 1U;
    CHECK(Vision_IsTimeout(VIS_TARGET_TIMEOUT_MS) == 0U);
    CHECK(Target(5U, VISION_TARGET_VALID));
    tick++;
    CHECK(Vision_IsTimeout(VIS_TARGET_TIMEOUT_MS) == 1U);
    CHECK(Target(0U, VISION_TARGET_TIMEOUT));
    CHECK(Vision_IsNew() == 0U);
    return 1;
}

static int UnconfirmedTagClearsTarget(void)
{
    Text("TAG=1;COLOR=Y\n");
    CHECK(Target(5U, VISION_TARGET_VALID));
    Text("TAG=-1;COLOR=R;ALIGN=1\n");
    CHECK(Target(0U, VISION_TARGET_NONE));
    CHECK(Vision_GetResult()->found == 1U);
    return 1;
}

static int AlignZeroClearsTarget(void)
{
    Text("TAG=1;COLOR=Y\n");
    CHECK(Target(5U, VISION_TARGET_VALID));
    Text("TAG=1;COLOR=B;ALIGN=0\n");
    CHECK(Target(0U, VISION_TARGET_NONE));
    CHECK(Vision_IsNew() == 1U);
    return 1;
}

static int SimulatedDisconnectAndNoise(void)
{
    Text("TAG=1;COLOR=Y\n");
    tick += VIS_TARGET_TIMEOUT_MS;
    Vision_Poll();
    CHECK(Target(0U, VISION_TARGET_TIMEOUT));

    Text("TAG=1;COL");
    uartRegisters.SR = USART_SR_ORE | USART_SR_NE | USART_SR_RXNE;
    uartRegisters.DR = 0xFFU;
    Vision_Poll();
    CHECK(uartRegisters.SR == 0U);
    CHECK(Target(0U, VISION_TARGET_INVALID));
    Text("TAG=1;COLOR=R\n");
    CHECK(Target(0U, VISION_TARGET_INVALID));

    Vision_ReceiveByte(VIS_HEAD1);
    Text("TAG=0;COLOR=Y\n");
    CHECK(Target(2U, VISION_TARGET_VALID));

    Text("TAG=0;");
    Vision_ReceiveByte(0x01U);
    Text("TAG=1;COLOR=B\n");
    CHECK(Target(0U, VISION_TARGET_INVALID));
    Text("TAG=1;COLOR=Y\n");
    return Target(5U, VISION_TARGET_VALID);
}

int main(int argc, char **argv)
{
    static const struct {
        const char *name;
        int (*run)(void);
    } cases[] = {
        { "confirmed text and new-frame flag", ConfirmedText },
        { "optional ALIGN", OptionalAlign },
        { "reordered fields, whitespace, lowercase color and CRLF", ReorderedFields },
        { "no target at startup", NoTargetAtStartup },
        { "illegal TAG", IllegalTag },
        { "illegal COLOR", IllegalColor },
        { "illegal ALIGN", IllegalAlign },
        { "missing fields", MissingFields },
        { "obsolete SIDE field", UndocumentedField },
        { "duplicate fields", DuplicateFields },
        { "64-byte valid text", LongestValidText },
        { "oversized text prefix and suffix rejected", OversizedText },
        { "resync after truncated ASCII", TruncatedText },
        { "resync after truncated AA55 and V", TruncatedBinary },
        { "valid V frame", ValidLegacyV },
        { "illegal legacy color", IllegalLegacyColor },
        { "legacy invalid circle and no target", LegacyCircle },
        { "valid AA55 frame", ValidLegacyAA },
        { "AA55 wrong checksum or command", InvalidBinaryChecksum },
        { "AA55 wrong payload length", InvalidBinaryLength },
        { "target expiry, including clock wrap", ExpiredTarget },
        { "unconfirmed TAG revokes old target", UnconfirmedTagClearsTarget },
        { "ALIGN=0 revokes old target", AlignZeroClearsTarget },
        { "simulated disconnect, overrun, noise and recovery", SimulatedDisconnectAndNoise },
    };

    if (argc == 4 && strcmp(argv[1], "--sample") == 0) {
        uint8_t expected = (uint8_t)strtoul(argv[3], NULL, 10);
        Reset();
        /* A no-target phone sample must also clear a previous valid frame. */
        Text("TAG=1;COLOR=Y\n");
        Text(argv[2]);
        Vision_ReceiveByte('\n');
        return Target(expected, expected == 0U ? VISION_TARGET_NONE
                                               : VISION_TARGET_VALID) ? 0 : 1;
    }
    if (argc != 1) {
        fprintf(stderr, "usage: test_vision [--sample TEXT TARGET]\n");
        return 2;
    }

    unsigned passed = 0U;
    const unsigned count = sizeof(cases) / sizeof(cases[0]);
    for (unsigned index = 0U; index < count; index++) {
        Reset();
        const int success = cases[index].run();
        printf("%s  %s\n", success ? "PASS" : "FAIL", cases[index].name);
        passed += (unsigned)success;
    }
    printf("%u/%u host vision scenarios passed\n", passed, count);
    return passed == count ? 0 : 1;
}

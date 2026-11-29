/**
 * @file PN532.cpp
 * @author Rennan Cockles (https://github.com/rennancockles) // Dawi (https://github.com/yourdawi)
 * @brief Read, Write and Emulate RFID tags using PN532 module
 * @version 0.2
 * @date 2026-02-22
 */

#include "PN532.h"
#include "apdu.h"
#include "core/bus_HAL.h"
#include "core/display.h"
#include "core/i2c_finder.h"
#include "core/sd_functions.h"
#include "core/type_convertion.h"
#include <algorithm>
#include <vector>

#ifndef GPIO_NUM_25
#define GPIO_NUM_25 25
#endif

#ifndef PN532_COMMAND_INRELEASE
#define PN532_COMMAND_INRELEASE (0x52)
#endif

// #define PN532_DEBUG
#ifdef PN532_DEBUG
#define PN532_DBG(...) Serial.printf(__VA_ARGS__)
#else
#define PN532_DBG(...)
#endif

namespace {
#if defined(PN532_IRQ) && defined(PN532_RF_REST)
template <typename T>
Adafruit_PN532 *asNfcPtr(T &obj) {
    return &obj;
}
#else
Adafruit_PN532 *asNfcPtr(Adafruit_PN532 *ptr) {
    return ptr;
}
#endif

bool waitReadyPreferIrq(Adafruit_PN532 &nfc, uint16_t timeoutMs) {
    if (nfc._irq >= 0) {
        uint32_t start = millis();
        while (digitalRead(nfc._irq) != LOW) {
            if (timeoutMs != 0 && (millis() - start) > timeoutMs) return false;
            delay(1);
            yield();
        }
        return true;
    }
    return nfc.waitready(timeoutMs);
}

bool sendCommandCheckAckPreferIrq(Adafruit_PN532 &nfc, uint8_t *cmd, uint8_t cmdLen, uint16_t timeoutMs) {
    nfc.writecommand(cmd, cmdLen);
    delay(1);
    if (!waitReadyPreferIrq(nfc, timeoutMs)) {
        PN532_DBG("[PN532]   sendCommand(0x%02X): waitReady#1 timeout\n", cmd[0]);
        return false;
    }
    if (!nfc.readack()) {
        PN532_DBG("[PN532]   sendCommand(0x%02X): readack() failed\n", cmd[0]);
        return false;
    }
    delay(1);
    if (!waitReadyPreferIrq(nfc, timeoutMs)) {
        PN532_DBG("[PN532]   sendCommand(0x%02X): waitReady#2 (response) timeout\n", cmd[0]);
        return false;
    }
    return true;
}

void releaseTargetCompat(Adafruit_PN532 &nfc) {
    uint8_t cmd[] = {PN532_COMMAND_INRELEASE, 0x00};
    if (!sendCommandCheckAckPreferIrq(nfc, cmd, sizeof(cmd), 200)) return;
    uint8_t frame[8] = {0};
    nfc.readdata(frame, sizeof(frame));
}

bool setParametersIso14443_4Picc(Adafruit_PN532 &nfc) {
    uint8_t cmd[] = {PN532_COMMAND_SETPARAMETERS, 0x20};
    if (!sendCommandCheckAckPreferIrq(nfc, cmd, sizeof(cmd), 1000)) {
        PN532_DBG("[PN532] SetParameters: sendCommandCheckAck failed\n");
        return false;
    }
    uint8_t frame[8] = {0};
    nfc.readdata(frame, sizeof(frame));
    return true;
}

bool tgInitAsTargetIrq(
    Adafruit_PN532 &nfc, const uint8_t sensRes[2], const uint8_t nfcid1[3], const uint8_t nfcid2[8],
    const uint8_t pad[8], const uint8_t sysCode[2], bool piccOnly
) {
    uint8_t target[] = {
        PN532_COMMAND_TGINITASTARGET,
        static_cast<uint8_t>(piccOnly ? 0x04 : 0x01),
        sensRes[0],
        sensRes[1],
        nfcid1[0],
        nfcid1[1],
        nfcid1[2],
        static_cast<uint8_t>(piccOnly ? 0x20 : 0x00),
        nfcid2[0],
        nfcid2[1],
        nfcid2[2],
        nfcid2[3],
        nfcid2[4],
        nfcid2[5],
        nfcid2[6],
        nfcid2[7],
        pad[0],
        pad[1],
        pad[2],
        pad[3],
        pad[4],
        pad[5],
        pad[6],
        pad[7],
        sysCode[0],
        sysCode[1],
        0xAA,
        0x99,
        0x88,
        0x77,
        0x66,
        0x55,
        0x44,
        0x33,
        0x22,
        0x11,
        0x00,
        0x0E,
        0x42,
        0x52,
        0x55,
        0x43,
        0x45,
        0x20,
        0x46,
        0x49,
        0x52,
        0x4d,
        0x57,
        0x41,
        0x52,
        0x45
    };

    if (!sendCommandCheckAckPreferIrq(nfc, target, sizeof(target), 5000)) {
        PN532_DBG("[PN532] TgInitAsTarget: sendCommandCheckAck failed\n");
        return false;
    }

    uint8_t frame[8] = {0};
    nfc.readdata(frame, sizeof(frame));
#ifdef PN532_DEBUG
    Serial.print("[PN532] TgInitAsTarget: response frame =");
    for (uint8_t i = 0; i < sizeof(frame); i++) Serial.printf(" %02X", frame[i]);
    Serial.println();
#endif
    if (frame[6] == 0x15) return true;
    if (frame[6] == (PN532_COMMAND_TGINITASTARGET + 1)) {
        uint8_t status = frame[7];
        if (status == 0x04) {
            PN532_DBG("[PN532] TgInitAsTarget: status byte=0x04 (known-bad on this bench unit, rejecting)\n");
            releaseTargetCompat(nfc);
            return false;
        }
        PN532_DBG("[PN532] TgInitAsTarget: status byte=0x%02X (accepted)\n", status);
        return status == 0x00 || status == 0x08 || status == 0x12 || status == 0x15 || status == 0x22;
    }
    PN532_DBG("[PN532] TgInitAsTarget: unexpected frame[6]=0x%02X (not TgInitAsTarget response)\n", frame[6]);
    return false;
}

bool tgGetDataIrq(Adafruit_PN532 &nfc, uint8_t *out, uint8_t maxLen, uint8_t *outLen, uint8_t *status) {
    uint8_t cmd = PN532_COMMAND_TGGETDATA;
    if (!sendCommandCheckAckPreferIrq(nfc, &cmd, 1, 1000)) return false;

    uint8_t frame[64] = {0};
    nfc.readdata(frame, sizeof(frame));
    if (frame[6] != (PN532_COMMAND_TGGETDATA + 1)) return false;

    *status = frame[7];
    uint8_t dataLen = frame[3] > 3 ? static_cast<uint8_t>(frame[3] - 3) : 0;
    uint8_t copyLen = std::min<uint8_t>(dataLen, maxLen);
    if (copyLen > 0) memcpy(out, frame + 8, copyLen);
    *outLen = copyLen;
    return true;
}

bool tgSetDataIrq(Adafruit_PN532 &nfc, const uint8_t *data, uint8_t dataLen) {
    if (dataLen == 0 || dataLen > 254) return false;

    uint8_t cmd[255] = {0};
    cmd[0] = PN532_COMMAND_TGSETDATA;
    memcpy(cmd + 1, data, dataLen);
    if (!sendCommandCheckAckPreferIrq(nfc, cmd, static_cast<uint8_t>(dataLen + 1), 1000)) return false;

    uint8_t frame[8] = {0};
    nfc.readdata(frame, sizeof(frame));
    if (frame[6] != (PN532_COMMAND_TGSETDATA + 1)) return false;
    return frame[7] == 0x00;
}

bool swOk(const uint8_t *rx, uint8_t len) { return len >= 2 && rx[len - 2] == 0x90 && rx[len - 1] == 0x00; }

int hexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

bool parseHexBytesAfterColon(const String &line, std::vector<uint8_t> &bytes) {
    bytes.clear();
    int colon = line.indexOf(':');
    if (colon < 0) return false;

    int hi = -1;
    for (int i = colon + 1; i < line.length(); i++) {
        int v = hexNibble(line.charAt(i));
        if (v < 0) continue;
        if (hi < 0) {
            hi = v;
        } else {
            bytes.push_back(static_cast<uint8_t>((hi << 4) | v));
            hi = -1;
        }
    }
    return !bytes.empty() && hi < 0;
}

bool extractNdefMessageFromPageDump(const String &dump, std::vector<uint8_t> &ndefOut) {
    ndefOut.clear();
    if (dump.length() == 0) return false;

    std::vector<uint8_t> userData;
    std::vector<uint8_t> lineBytes;
    int pos = 0;

    while (pos < dump.length()) {
        int nl = dump.indexOf('\n', pos);
        if (nl < 0) nl = dump.length();

        String line = dump.substring(pos, nl);
        line.trim();
        pos = nl + 1;

        if (!line.startsWith("Page ")) continue;

        int colon = line.indexOf(':');
        if (colon < 0) continue;

        int page = line.substring(5, colon).toInt();
        if (page < 4) continue;

        if (!parseHexBytesAfterColon(line, lineBytes)) continue;
        if (lineBytes.size() < 4) continue;

        userData.insert(userData.end(), lineBytes.begin(), lineBytes.begin() + 4);
    }

    if (userData.empty()) return false;

    size_t i = 0;
    while (i < userData.size()) {
        uint8_t tlv = userData[i++];

        if (tlv == 0x00) continue;
        if (tlv == 0xFE) break;

        if (i >= userData.size()) return false;

        uint32_t len = userData[i++];
        if (len == 0xFF) {
            if (i + 1 >= userData.size()) return false;
            len = (static_cast<uint32_t>(userData[i]) << 8) | userData[i + 1];
            i += 2;
        }

        if (i + len > userData.size()) return false;

        if (tlv == 0x03) {
            ndefOut.assign(userData.begin() + i, userData.begin() + i + len);
            return !ndefOut.empty();
        }

        i += len;
    }

    return false;
}

bool buildNdefMessageFromStruct(const RFIDInterface::NdefMessage &src, std::vector<uint8_t> &ndefOut) {
    ndefOut.clear();
    if (src.messageSize == 0) return false;
    if (src.payloadSize == 0) return false;

    ndefOut.reserve(4 + src.payloadSize);
    ndefOut.push_back(src.header);
    ndefOut.push_back(src.tnf);
    ndefOut.push_back(src.payloadSize);
    ndefOut.push_back(src.payloadType);
    ndefOut.insert(ndefOut.end(), src.payload, src.payload + src.payloadSize);

    return ndefOut.size() == src.messageSize;
}

bool detectPassiveTagCompat(
    Adafruit_PN532 *nfc, uint8_t cardBaudRate = PN532_MIFARE_ISO14443A,
    uint8_t *outUid = nullptr, uint8_t *outLen = nullptr
) {
    if (!nfc) return false;
    uint8_t tmpUid[7] = {0};
    uint8_t tmpLen = 0;
    if (!nfc->startPassiveTargetIDDetection(cardBaudRate)) return false;
    if (!nfc->readDetectedPassiveTargetID(tmpUid, &tmpLen)) return false;
    if (outUid && tmpLen > 0) {
        memcpy(outUid, tmpUid, tmpLen > 7 ? 7 : tmpLen);
    }
    if (outLen) {
        *outLen = tmpLen;
    }
    return true;
}
} // namespace

PN532::PN532(CONNECTION_TYPE connection_type) {
    _connection_type = connection_type;
    _use_i2c = (connection_type == I2C || connection_type == I2C_SPI);
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return;
    if (!_use_i2c)
        dev->setInterface(
            bruceConfigPins.PN532_bus.sck,
            bruceConfigPins.PN532_bus.miso,
            bruceConfigPins.PN532_bus.mosi,
            bruceConfigPins.PN532_bus.cs
        );
}

bool PN532::begin() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return false;

    if (_use_i2c && !_i2cLease) {
#ifdef M5STICK
        if (_connection_type == CONNECTION_TYPE::I2C_SPI) {
            _i2cLease = i2cLeasePins(GPIO_NUM_26, GPIO_NUM_25);
        } else
#endif
        {
            I2CDeviceQuery query{PN532_I2C_ADDRESS};
            query.retries = 3;
            query.fallbackToUser = true;
            _i2cLease = i2cLeaseDevice(query);
        }
        if (!_i2cLease) {
            PN532_DBG("[PN532] begin: FAILED - no I2C bus available\n");
            displayError("PN532: I2C bus unavailable", true);
            return false;
        }
        dev->setInterface(_i2cLease.wire());
    }

    PN532_DBG(
        "[PN532] begin: connection_type=%d use_i2c=%d bus=%s found=%d\n",
        (int)_connection_type,
        (int)_use_i2c,
        _use_i2c ? i2cBusLabel(_i2cLease.bus()).c_str() : "SPI",
        (int)_i2cLease.found()
    );

    bool i2c_check = true;
    if (_use_i2c) i2c_check = i2cProbe(_i2cLease, PN532_I2C_ADDRESS);
    PN532_DBG("[PN532] begin: i2c_check=%d (addr 0x%02X)\n", (int)i2c_check, PN532_I2C_ADDRESS);

    dev->begin();

    uint32_t versiondata = dev->getFirmwareVersion();
    PN532_DBG(
        "[PN532] begin: versiondata=0x%08lX result=%d\n",
        (unsigned long)versiondata,
        (int)(i2c_check || versiondata)
    );

    return i2c_check || versiondata;
}

int PN532::read(int cardBaudRate) {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    pageReadStatus = FAILURE;

    if (cardBaudRate == PN532_MIFARE_ISO14443A) {
        uint8_t rawUid[7] = {0};
        uint8_t rawLen = 0;
        if (!detectPassiveTagCompat(dev, cardBaudRate, rawUid, &rawLen)) return TAG_NOT_PRESENT;
        uid.size = rawLen;
        memcpy(uid.uidByte, rawUid, rawLen > 7 ? 7 : rawLen);
        format_data();
        set_uid();
    } else {
        return TAG_NOT_PRESENT;
    }

    displayInfo("Reading data blocks...");
    pageReadStatus = read_data_blocks();
    pageReadSuccess = pageReadStatus == SUCCESS;
    return SUCCESS;
}

int PN532::clone() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    uint8_t rawUid[7] = {0};
    uint8_t rawLen = 0;
    if (!detectPassiveTagCompat(dev, PN532_MIFARE_ISO14443A, rawUid, &rawLen)) return TAG_NOT_PRESENT;

    uid.size = rawLen > 7 ? 7 : rawLen;
    memcpy(uid.uidByte, rawUid, uid.size);

    uint8_t data[16];
    byte bcc = 0;
    int i;
    for (i = 0; i < uid.size; i++) {
        data[i] = uid.uidByte[i];
        bcc = bcc ^ uid.uidByte[i];
    }
    data[i++] = bcc;
    data[i++] = uid.sak;
    data[i++] = uid.atqaByte[1];
    data[i++] = uid.atqaByte[0];
    byte tmp = 0;
    while (i < 16) data[i++] = 0x62 + tmp++;

    uint8_t num = 0;
    while (!detectPassiveTagCompat(dev, PN532_MIFARE_ISO14443A, rawUid, &rawLen) && num++ < 5) {
        displayTextLine("hold on...");
        delay(10);
    }

    if (rawLen > 0) {
        uid.size = rawLen > 7 ? 7 : rawLen;
        memcpy(uid.uidByte, rawUid, uid.size);
    }

    if (authenticate_mifare_classic(0) == SUCCESS && dev->mifareclassic_WriteDataBlock(0, data)) {
        return SUCCESS;
    }
    return FAILURE;
}

int PN532::erase() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    if (!detectPassiveTagCompat(dev)) return TAG_NOT_PRESENT;

    return erase_data_blocks();
}

int PN532::write(int cardBaudRate) {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    if (cardBaudRate == PN532_MIFARE_ISO14443A) {
        if (!detectPassiveTagCompat(dev)) return TAG_NOT_PRESENT;
    } else {
        return TAG_NOT_PRESENT;
    }

    return write_data_blocks();
}

int PN532::write_ndef() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    if (!detectPassiveTagCompat(dev)) return TAG_NOT_PRESENT;

    return write_ndef_blocks();
}

int PN532::emulate() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    static constexpr uint8_t kInsSelectFile = 0xA4;
    static constexpr uint8_t kInsReadBinary = 0xB0;
    static constexpr uint8_t kInsUpdateBinary = 0xD6;
    static constexpr uint16_t kNdefMaxLen = 128;
    static constexpr uint8_t kMaxResponseData = 252;
    static const std::vector<uint8_t> kCcFile = {
        0x00, 0x0F, 0x20, 0x00, 0x3B, 0x00, 0x34, 0x04, 0x06, 0xE1, 0x04, 0x00, 0x80, 0x00, 0xFF
    };
    static const std::vector<uint8_t> kNdefAidSelectByName = {
        0x00, 0x07, 0xD2, 0x76, 0x00, 0x00, 0x85, 0x01, 0x01
    };
    static const std::vector<uint8_t> kSwOk = {0x90, 0x00};
    static const std::vector<uint8_t> kSwNotFound = {0x6A, 0x82};
    static const std::vector<uint8_t> kSwNotSupported = {0x6A, 0x81};
    static const std::vector<uint8_t> kSwEof = {0x62, 0x82};

    bool wantFelica = (emuMode == "felica") || printableUID.picc_type == "FeliCa";

    std::vector<uint8_t> emulatedNdefMessage;
    if (!wantFelica) {
        if (!rawNdefRecord.empty()) {
            emulatedNdefMessage = rawNdefRecord;
        } else {
            bool canParseUltralightDump = (uid.sak == PICC_TYPE_MIFARE_UL);
            if ((!canParseUltralightDump ||
                 !extractNdefMessageFromPageDump(strAllPages, emulatedNdefMessage))) {
                if (!buildNdefMessageFromStruct(this->ndefMessage, emulatedNdefMessage)) {
                    std::vector<uint8_t> uriPayload = Ndef::urlNdefAbbrv("https://bruce.computer");
                    emulatedNdefMessage = Ndef::newMessage(uriPayload);
                }
            }
        }
    }
    bool hasNdefFile = !emulatedNdefMessage.empty() && emulatedNdefMessage.size() <= (kNdefMaxLen - 2);
    PN532_DBG(
        "[PN532] emulate: wantFelica=%d ndefMessage.messageSize=%d payloadSize=%d builtSize=%d "
        "hasNdefFile=%d\n",
        (int)wantFelica,
        (int)ndefMessage.messageSize,
        (int)ndefMessage.payloadSize,
        (int)emulatedNdefMessage.size(),
        (int)hasNdefFile
    );
    if (!wantFelica && !hasNdefFile) return FAILURE;

    std::vector<uint8_t> ndefFile;
    if (hasNdefFile) {
        ndefFile.assign(kNdefMaxLen, 0x00);
        ndefFile[0] = static_cast<uint8_t>((emulatedNdefMessage.size() >> 8) & 0xFF);
        ndefFile[1] = static_cast<uint8_t>(emulatedNdefMessage.size() & 0xFF);
        memcpy(ndefFile.data() + 2, emulatedNdefMessage.data(), emulatedNdefMessage.size());
    }

    TagFile currentFile = TagFile::NONE;
    bool hadInteraction = false;
    bool targetArmed = false;
    uint32_t start = millis();
    uint32_t nextArmTry = 0;
    bool targetReady = false;

    if (_use_i2c && _i2cLease) {
        _i2cLease.setClock(100000);
        _i2cLease.setTimeOut(50);
    }
    dev->reset();
    delay(10);
    dev->wakeup();
    if (!wantFelica) {
        if (!setParametersIso14443_4Picc(*dev)) {
            PN532_DBG("[PN532] emulate: SetParameters(fISO14443-4_PICC) failed\n");
        }
    }

    uint8_t sensRes[2] = {0x08, 0x00};
    uint8_t nfcid1[3] = {0xDC, 0x44, 0x20};
    if (printableUID.uid.length() > 0 && !wantFelica && uid.size == 4) {
        nfcid1[0] = uid.uidByte[1];
        nfcid1[1] = uid.uidByte[2];
        nfcid1[2] = uid.uidByte[3];
        if (printableUID.atqa.length() >= 4) {
            sensRes[0] = uid.atqaByte[0];
            sensRes[1] = uid.atqaByte[1];
        }
    }

    uint8_t nfcid2[8] = {0x01, 0xFE, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7};
    uint8_t pad[8] = {0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7};
    uint8_t sysCode[2] = {0xFF, 0xFF};
    if (wantFelica && printableUID.picc_type == "FeliCa") {
        memcpy(nfcid2, uid.uidByte, 8);

        String pmmStr = printableUID.sak;
        pmmStr.trim();
        pmmStr.replace(" ", "");
        if (pmmStr.length() >= 16) {
            for (uint8_t i = 0; i < 8; i++) {
                pad[i] = strtoul(pmmStr.substring(i * 2, i * 2 + 2).c_str(), NULL, 16);
            }
        }

        String sysStr = printableUID.atqa;
        sysStr.trim();
        while (sysStr.length() < 4) sysStr = "0" + sysStr;
        if (sysStr.length() >= 4) {
            sysCode[0] = strtoul(sysStr.substring(0, 2).c_str(), NULL, 16);
            sysCode[1] = strtoul(sysStr.substring(2, 4).c_str(), NULL, 16);
        }
        PN532_DBG(
            "[PN532] emulate: FeliCa identity IDm=%02X%02X%02X%02X%02X%02X%02X%02X sys=%02X%02X\n",
            nfcid2[0],
            nfcid2[1],
            nfcid2[2],
            nfcid2[3],
            nfcid2[4],
            nfcid2[5],
            nfcid2[6],
            nfcid2[7],
            sysCode[0],
            sysCode[1]
        );
    }

#ifdef PN532_DEBUG
    uint32_t dbgLastArmLog = 0;
    uint32_t dbgArmFailCount = 0;
    bool dbgWasReady = false;
#endif
    while (millis() - start < 60000) {
        if (check(EscPress) || returnToMenu) {
            PN532_DBG("[PN532] emulate: exiting loop (EscPress/returnToMenu)\n");
            returnToMenu = true;
            break;
        }
        yield();
        if (!targetReady && millis() >= nextArmTry) {
            targetReady = tgInitAsTargetIrq(*dev, sensRes, nfcid1, nfcid2, pad, sysCode, !wantFelica);
            nextArmTry = millis() + 300;
            currentFile = TagFile::NONE;
            if (targetReady) targetArmed = true;
#ifdef PN532_DEBUG
            if (targetReady && !dbgWasReady) {
                PN532_DBG(
                    "[PN532] emulate: target armed (TgInitAsTarget OK) after %lu fail(s)\n",
                    (unsigned long)dbgArmFailCount
                );
                dbgArmFailCount = 0;
            } else if (!targetReady) {
                dbgArmFailCount++;
                if (millis() - dbgLastArmLog > 2000) {
                    PN532_DBG(
                        "[PN532] emulate: TgInitAsTarget still failing (%lu attempts so far)\n",
                        (unsigned long)dbgArmFailCount
                    );
                    dbgLastArmLog = millis();
                }
            }
            dbgWasReady = targetReady;
#endif
            if (!targetReady) {
                delay(20);
                continue;
            }
        }
        if (!targetReady) {
            delay(20);
            continue;
        }

        uint8_t request[255] = {0};
        uint8_t request_len = 0;
        uint8_t tgStatus = 0xFF;
        bool gotData = tgGetDataIrq(*dev, request, sizeof(request), &request_len, &tgStatus);
        for (uint8_t retry = 0; !gotData && retry < 3; retry++) {
            delay(50);
            gotData = tgGetDataIrq(*dev, request, sizeof(request), &request_len, &tgStatus);
            if (gotData)
                PN532_DBG(
                    "[PN532] emulate: tgGetData recovered after %d retr%s\n",
                    retry + 1,
                    retry == 0 ? "y" : "ies"
                );
        }
        if (!gotData) {
            PN532_DBG("[PN532] emulate: tgGetData transport failure -> re-arming\n");
            releaseTargetCompat(*dev);
            targetReady = false;
#ifdef PN532_DEBUG
            dbgWasReady = false;
#endif
            delay(20);
            continue;
        }
        if (tgStatus == 0x29) {
            PN532_DBG("[PN532] emulate: target released by initiator (status 0x29) -> re-arming\n");
            releaseTargetCompat(*dev);
            targetReady = false;
            delay(20);
            continue;
        }
        if (tgStatus != 0x00 || request_len < 1) {
            delay(10);
            continue;
        }

        if (wantFelica) {
            PN532_DBG(
                "[PN532] emulate: FeliCa proprietary command received (%d bytes), not answered\n",
                (int)request_len
            );
            hadInteraction = true;
            delay(10);
            continue;
        }

        if (request_len < 5) {
            delay(10);
            continue;
        }

        std::vector<uint8_t> apdu(request, request + request_len);
        if (apdu.size() < 5) {
            delay(10);
            continue;
        }
        uint8_t ins = apdu[ApduCommand::C_APDU_INS];
        uint8_t p1 = apdu[ApduCommand::C_APDU_P1];
        uint8_t p2 = apdu[ApduCommand::C_APDU_P2];
        uint8_t lc = apdu[ApduCommand::C_APDU_LC];
        uint16_t p1p2 = (static_cast<uint16_t>(p1) << 8) | p2;
        std::vector<uint8_t> response;
        PN532_DBG(
            "[PN532] emulate: APDU ins=0x%02X p1=0x%02X p2=0x%02X lc=%d len=%d\n",
            ins,
            p1,
            p2,
            lc,
            (int)apdu.size()
        );

        if (ins == kInsSelectFile) {
            if (p1 == ApduCommand::C_APDU_P1_SELECT_BY_ID) {
                if (p2 != 0x0C) {
                    response = kSwOk;
                } else if (
                    lc == 2 && apdu.size() >= 7 && apdu[ApduCommand::C_APDU_DATA] == 0xE1 &&
                    (apdu[ApduCommand::C_APDU_DATA + 1] == 0x03 || apdu[ApduCommand::C_APDU_DATA + 1] == 0x04)
                ) {
                    currentFile = (apdu[ApduCommand::C_APDU_DATA + 1] == 0x03) ? TagFile::CC : TagFile::NDEF;
                    response = kSwOk;
                } else {
                    response = kSwNotFound;
                }
            } else if (p1 == ApduCommand::C_APDU_P1_SELECT_BY_NAME) {
                if (apdu.size() >= 12 &&
                    memcmp(kNdefAidSelectByName.data(), apdu.data() + ApduCommand::C_APDU_P2, 9) == 0) {
                    response = kSwOk;
                } else {
                    response = kSwNotSupported;
                }
            } else {
                response = kSwNotSupported;
            }
        } else if (ins == kInsReadBinary) {
            if (currentFile == TagFile::NONE) {
                response = kSwNotFound;
            } else if (p1p2 > kNdefMaxLen) {
                response = kSwEof;
            } else {
                size_t dataLen = (lc == 0) ? kMaxResponseData : std::min<size_t>(lc, kMaxResponseData);
                if (currentFile == TagFile::CC) {
                    for (size_t i = 0; i < dataLen; i++) {
                        size_t idx = static_cast<size_t>(p1p2) + i;
                        response.push_back(idx < kCcFile.size() ? kCcFile[idx] : 0x00);
                    }
                } else {
                    for (size_t i = 0; i < dataLen; i++) {
                        size_t idx = static_cast<size_t>(p1p2) + i;
                        response.push_back(idx < ndefFile.size() ? ndefFile[idx] : 0x00);
                    }
                }
                response.insert(response.end(), kSwOk.begin(), kSwOk.end());
            }
        } else if (ins == kInsUpdateBinary) {
            response = kSwNotSupported;
        } else {
            response = kSwNotSupported;
        }

        hadInteraction = true;
        if (response.empty() || response.size() > 254) {
            PN532_DBG(
                "[PN532] emulate: built empty/oversized response (%d bytes) -> re-arming\n",
                (int)response.size()
            );
            releaseTargetCompat(*dev);
            targetReady = false;
            delay(20);
            continue;
        }
        PN532_DBG(
            "[PN532] emulate: response %d bytes, SW=%02X%02X\n",
            (int)response.size(),
            response[response.size() - 2],
            response[response.size() - 1]
        );
        if (!tgSetDataIrq(*dev, response.data(), static_cast<uint8_t>(response.size()))) {
            PN532_DBG("[PN532] emulate: tgSetData failed -> re-arming\n");
            releaseTargetCompat(*dev);
            targetReady = false;
            delay(20);
        }
    }

    releaseTargetCompat(*dev);
    PN532_DBG(
        "[PN532] emulate: loop exit hadInteraction=%d targetArmed=%d returnToMenu=%d\n",
        (int)hadInteraction,
        (int)targetArmed,
        (int)returnToMenu
    );
    if (hadInteraction) return SUCCESS;
    return targetArmed ? TAG_NOT_PRESENT : FAILURE;
}

String PN532::emulationCaveat() const {
    if (printableUID.picc_type == "FeliCa") {
        return "PN532 limitation: only IDm/PMm identity is emulated, "
               "block reads (Read Without Encryption) are not supported.";
    }
    if (uid.sak == PICC_TYPE_MIFARE_UL && totalPages > 0 && strAllPages.length() > 0) {
        return "PN532 limitation: only the NDEF content is emulated (as a "
               "Type 4 Tag), not a byte-perfect raw memory clone.";
    }
    return "";
}

int PN532::load() {
    String filepath;
    File file;
    FS *fs;

    if (!getFsStorage(fs)) return FAILURE;
    filepath = loopSD(*fs, true, "RFID|NFC", "/BruceRFID");
    file = fs->open(filepath, FILE_READ);

    if (!file) { return FAILURE; }

    String line;
    String strData;
    strAllPages = "";
    pageReadSuccess = true;

    while (file.available()) {
        line = file.readStringUntil('\n');
        strData = line.substring(line.indexOf(":") + 1);
        strData.trim();
        if (line.startsWith("Device type:")) printableUID.picc_type = strData;
        if (line.startsWith("UID:")) printableUID.uid = strData;
        if (line.startsWith("SAK:")) printableUID.sak = strData;
        if (line.startsWith("ATQA:")) printableUID.atqa = strData;
        if (line.startsWith("Manufacture id:")) printableUID.sak = strData;
        if (line.startsWith("Blocks total:") || line.startsWith("Pages total:")) {
            dataPages = strData.toInt();
            totalPages = dataPages;
        }
        if (line.startsWith("Pages read:") || line.startsWith("Blocks read:")) pageReadSuccess = false;
        if (line.startsWith("Page ") || line.startsWith("Block ")) strAllPages += line + "\n";
    }

    file.close();
    delay(100);
    parse_data();

    return SUCCESS;
}

int PN532::save(const String &filename) {
    FS *fs;
    if (!getFsStorage(fs)) return FAILURE;

    File file = createNewFile(fs, "/BruceRFID", filename + ".rfid");

    if (!file) { return FAILURE; }

    file.println("Filetype: Bruce RFID File");
    file.println("Version 1");
    file.println("Device type: " + printableUID.picc_type);
    file.println("# UID, ATQA and SAK are common for all formats");
    file.println("UID: " + printableUID.uid);
    if (printableUID.picc_type != "FeliCa") {
        file.println("SAK: " + printableUID.sak);
        file.println("ATQA: " + printableUID.atqa);
        file.println("# Memory dump");
        file.println("Pages total: " + String(dataPages));
        if (!pageReadSuccess) file.println("Pages read: " + String(dataPages));
    } else {
        file.println("Manufacture id: " + printableUID.sak);
        file.println("Blocks total: " + String(totalPages));
        file.println("Blocks read: " + String(dataPages));
    }
    file.print(strAllPages);

    file.close();
    delay(100);
    return SUCCESS;
}

String PN532::get_tag_type() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return "";
    String tag_type = "Unknown";

    switch (uid.sak) {
        case PICC_TYPE_MIFARE_MINI: tag_type = "MIFARE Mini"; break;
        case PICC_TYPE_MIFARE_1K: tag_type = "MIFARE Classic 1K"; break;
        case PICC_TYPE_MIFARE_4K: tag_type = "MIFARE Classic 4K"; break;
        case PICC_TYPE_MIFARE_UL:
            tag_type = "MIFARE Ultralight";
            switch (totalPages) {
                case 45: tag_type = "NTAG213"; break;
                case 135: tag_type = "NTAG215"; break;
                case 231: tag_type = "NTAG216"; break;
                default: break;
            }
            break;
        default:
            if (uid.sak & 0x20) tag_type = "ISO14443-4 PICC";
            break;
    }

    return tag_type;
}

void PN532::set_uid() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return;
    if (uid.size == 0) uid.size = 4;
}

void PN532::format_data() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return;
    byte bcc = 0;

    printableUID.picc_type = get_tag_type();

    printableUID.sak = uid.sak < 0x10 ? "0" : "";
    printableUID.sak += String(uid.sak, HEX);
    printableUID.sak.toUpperCase();

    for (byte i = 0; i < uid.size; i++) { bcc = bcc ^ uid.uidByte[i]; }
    printableUID.uid = hexToStr(uid.uidByte, uid.size);

    printableUID.bcc = bcc < 0x10 ? "0" : "";
    printableUID.bcc += String(bcc, HEX);
    printableUID.bcc.toUpperCase();

    printableUID.atqa = hexToStr(uid.atqaByte, 2);
}

void PN532::format_data_felica(uint8_t idm[8], uint8_t pmm[8], uint16_t sys_code) {
    printableUID.picc_type = "FeliCa";
    printableUID.uid = hexToStr(idm, 8);
    printableUID.sak = hexToStr(pmm, 8);
    printableUID.atqa = String(sys_code, HEX);

    memcpy(uid.uidByte, idm, 8);
}

void PN532::parse_data() {
    String strUID = printableUID.uid;
    strUID.trim();
    strUID.replace(" ", "");
    uid.size = strUID.length() / 2;
    for (size_t i = 0; i < strUID.length(); i += 2) {
        uid.uidByte[i / 2] = strtoul(strUID.substring(i, i + 2).c_str(), NULL, 16);
    }

    printableUID.sak.trim();
    uid.sak = strtoul(printableUID.sak.c_str(), NULL, 16);

    String strAtqa = printableUID.atqa;
    strAtqa.trim();
    strAtqa.replace(" ", "");
    for (size_t i = 0; i < strAtqa.length(); i += 2) {
        uid.atqaByte[i / 2] = strtoul(strAtqa.substring(i, i + 2).c_str(), NULL, 16);
    }
}

int PN532::read_data_blocks() {
    dataPages = 0;
    totalPages = 0;
    int readStatus = FAILURE;

    strAllPages = "";

    if (printableUID.picc_type != "FeliCa") {
        if (uid.sak & 0x20) {
            readStatus = read_ndef_t4t_data();
        } else {
            switch (uid.sak) {
                case PICC_TYPE_MIFARE_MINI:
                case PICC_TYPE_MIFARE_1K:
                case PICC_TYPE_MIFARE_4K: readStatus = read_mifare_classic_data_blocks(); break;

                case PICC_TYPE_MIFARE_UL:
                    readStatus = read_mifare_ultralight_data_blocks();
                    if (totalPages == 0) totalPages = dataPages;
                    break;

                default: break;
            }
        }
    } else {
        readStatus = read_felica_data();
    }

    return readStatus;
}

int PN532::read_mifare_classic_data_blocks() {
    byte no_of_sectors = 0;
    int sectorReadStatus = FAILURE;

    switch (uid.sak) {
        case PICC_TYPE_MIFARE_MINI:
            no_of_sectors = 5;
            totalPages = 20;
            break;

        case PICC_TYPE_MIFARE_1K:
            no_of_sectors = 16;
            totalPages = 64;
            break;

        case PICC_TYPE_MIFARE_4K:
            no_of_sectors = 40;
            totalPages = 256;
            break;

        default:
            break;
    }

    if (no_of_sectors) {
        for (int8_t i = 0; i < no_of_sectors; i++) {
            sectorReadStatus = read_mifare_classic_data_sector(i);
            if (sectorReadStatus != SUCCESS) break;
        }
    }
    return sectorReadStatus;
}

int PN532::read_mifare_classic_data_sector(byte sector) {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    byte firstBlock;
    byte no_of_blocks;

    if (sector < 32) {
        no_of_blocks = 4;
        firstBlock = sector * no_of_blocks;
    } else if (sector < 40) {
        no_of_blocks = 16;
        firstBlock = 128 + (sector - 32) * no_of_blocks;
    } else {
        return FAILURE;
    }

    byte buffer[18];
    byte blockAddr;
    String strPage;

    int authStatus = authenticate_mifare_classic(firstBlock);
    if (authStatus != SUCCESS) return authStatus;

    for (int8_t blockOffset = 0; blockOffset < no_of_blocks; blockOffset++) {
        strPage = "";
        blockAddr = firstBlock + blockOffset;

        if (!dev->mifareclassic_ReadDataBlock(blockAddr, buffer)) return FAILURE;

        strPage = hexToStr(buffer, 16);

        strAllPages += "Page " + String(dataPages) + ": " + strPage + "\n";
        dataPages++;
    }

    return SUCCESS;
}

int PN532::authenticate_mifare_classic(byte block) {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return TAG_AUTH_ERROR;
    bruceConfig.ensureMifareKeysLoaded();
    uint8_t successA = 0;
    uint8_t successB = 0;

    for (auto key : keys) {
        successA = dev->mifareclassic_AuthenticateBlock(uid.uidByte, uid.size, block, 0, key);
        if (successA) break;

        if (!detectPassiveTagCompat(dev)) {
            return TAG_NOT_PRESENT;
        }
    }

    if (!successA) {
        uint8_t keyA[6];

        for (const auto &mifKey : bruceConfig.mifareKeys) {
            for (size_t i = 0; i < mifKey.length(); i += 2) {
                keyA[i / 2] = strtoul(mifKey.substring(i, i + 2).c_str(), NULL, 16);
            }

            successA = dev->mifareclassic_AuthenticateBlock(uid.uidByte, uid.size, block, 0, keyA);
            if (successA) break;

            if (!detectPassiveTagCompat(dev)) {
                return TAG_NOT_PRESENT;
            }
        }
    }

    for (auto key : keys) {
        successB = dev->mifareclassic_AuthenticateBlock(uid.uidByte, uid.size, block, 1, key);
        if (successB) break;

        if (!detectPassiveTagCompat(dev)) {
            return TAG_NOT_PRESENT;
        }
    }

    if (!successB) {
        uint8_t keyB[6];

        for (const auto &mifKey : bruceConfig.mifareKeys) {
            for (size_t i = 0; i < mifKey.length(); i += 2) {
                keyB[i / 2] = strtoul(mifKey.substring(i, i + 2).c_str(), NULL, 16);
            }

            successB = dev->mifareclassic_AuthenticateBlock(uid.uidByte, uid.size, block, 1, keyB);
            if (successB) break;

            if (!detectPassiveTagCompat(dev)) {
                return TAG_NOT_PRESENT;
            }
        }
    }

    return (successA && successB) ? SUCCESS : TAG_AUTH_ERROR;
}

int PN532::read_mifare_ultralight_data_blocks() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    uint8_t success;
    byte buffer[18];
    byte i;
    String strPage = "";

    uint8_t buf[4];
    dev->mifareultralight_ReadPage(3, buf);
    switch (buf[2]) {
        case 0x12: totalPages = 45; break;
        case 0x3E: totalPages = 135; break;
        case 0x6D: totalPages = 231; break;
        default: totalPages = 64; break;
    }

    for (byte page = 0; page < totalPages; page += 4) {
        success = dev->ntag2xx_ReadPage(page, buffer);
        if (!success) return FAILURE;

        for (byte offset = 0; offset < 4; offset++) {
            strPage = "";
            for (byte index = 0; index < 4; index++) {
                i = 4 * offset + index;
                strPage += buffer[i] < 0x10 ? F(" 0") : F(" ");
                strPage += String(buffer[i], HEX);
            }
            strPage.trim();
            strPage.toUpperCase();

            strAllPages += "Page " + String(dataPages) + ": " + strPage + "\n";
            dataPages++;
            if (dataPages >= totalPages) break;
        }
    }

    return SUCCESS;
}

int PN532::read_ndef_t4t_data() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    dev->_inListedTag = 1;

    uint8_t rx[250];
    uint8_t rxLen;

    static uint8_t selApp[] = {0x00, 0xA4, 0x04, 0x00, 0x07, 0xD2, 0x76, 0x00, 0x00, 0x85, 0x01, 0x01, 0x00};
    rxLen = sizeof(rx);
    if (!dev->inDataExchange(selApp, sizeof(selApp), rx, &rxLen) || !swOk(rx, rxLen)) return FAILURE;

    static uint8_t selCC[] = {0x00, 0xA4, 0x00, 0x0C, 0x02, 0xE1, 0x03};
    rxLen = sizeof(rx);
    if (!dev->inDataExchange(selCC, sizeof(selCC), rx, &rxLen) || !swOk(rx, rxLen)) return FAILURE;

    static uint8_t readCC[] = {0x00, 0xB0, 0x00, 0x00, 0x0F};
    rxLen = sizeof(rx);
    if (!dev->inDataExchange(readCC, sizeof(readCC), rx, &rxLen) || !swOk(rx, rxLen) || rxLen < 15 + 2) {
        return FAILURE;
    }
    uint16_t ndefFileId = (static_cast<uint16_t>(rx[9]) << 8) | rx[10];
    uint16_t maxNdef = (static_cast<uint16_t>(rx[11]) << 8) | rx[12];

    uint8_t selNdef[] = {
        0x00,
        0xA4,
        0x00,
        0x0C,
        0x02,
        static_cast<uint8_t>(ndefFileId >> 8),
        static_cast<uint8_t>(ndefFileId & 0xFF)
    };
    rxLen = sizeof(rx);
    if (!dev->inDataExchange(selNdef, sizeof(selNdef), rx, &rxLen) || !swOk(rx, rxLen)) return FAILURE;

    static uint8_t readNlen[] = {0x00, 0xB0, 0x00, 0x00, 0x02};
    rxLen = sizeof(rx);
    if (!dev->inDataExchange(readNlen, sizeof(readNlen), rx, &rxLen) || rxLen < 4) return FAILURE;
    uint16_t ndefLen = (static_cast<uint16_t>(rx[0]) << 8) | rx[1];

    printableUID.picc_type = "NDEF T4T";
    strAllPages = "";
    strAllPages += "NDEF file: " + String(ndefFileId, HEX) + " (max " + String(maxNdef) + ")\n";
    strAllPages += "NDEF len: " + String(ndefLen) + "\n";

    if (ndefLen > 0) {
        uint8_t toRead = (ndefLen > 240) ? 240 : static_cast<uint8_t>(ndefLen);
        uint8_t readMsg[] = {0x00, 0xB0, 0x00, 0x02, toRead};
        rxLen = sizeof(rx);
        if (dev->inDataExchange(readMsg, sizeof(readMsg), rx, &rxLen) && rxLen >= toRead) {
            strAllPages += "NDEF: " + hexToStr(rx, toRead) + "\n";
        }
    }

    dataPages = 1;
    totalPages = 1;
    return SUCCESS;
}

int PN532::read_felica_data() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    return FAILURE;
}

int PN532::write_data_blocks() {
    String pageLine = "";
    String strBytes = "";
    int lineBreakIndex;
    int pageIndex;
    bool blockWriteSuccess;
    int totalSize = strAllPages.length();

    while (strAllPages.length() > 0) {
        lineBreakIndex = strAllPages.indexOf("\n");

        if (lineBreakIndex < 0) { break; }

        pageLine = strAllPages.substring(0, lineBreakIndex);
        strAllPages = strAllPages.substring(lineBreakIndex + 1);

        pageIndex = pageLine.substring(5, pageLine.indexOf(":")).toInt();
        strBytes = pageLine.substring(pageLine.indexOf(":") + 1);
        strBytes.trim();

        if (pageIndex == 0) continue;

        if (printableUID.picc_type != "FeliCa") {
            switch (uid.sak) {
                case PICC_TYPE_MIFARE_MINI:
                case PICC_TYPE_MIFARE_1K:
                case PICC_TYPE_MIFARE_4K:
                    if (pageIndex == 0 || (pageIndex + 1) % 4 == 0) continue;
                    blockWriteSuccess = write_mifare_classic_data_block(pageIndex, strBytes);
                    break;

                case PICC_TYPE_MIFARE_UL:
                    if (pageIndex < 4 || pageIndex >= dataPages - 5) continue;
                    blockWriteSuccess = write_mifare_ultralight_data_block(pageIndex, strBytes);
                    break;

                default: blockWriteSuccess = false; break;
            }
        } else {
            blockWriteSuccess = write_felica_data_block(pageIndex, strBytes);
        }

        if (!blockWriteSuccess) return FAILURE;

        progressHandler(totalSize - strAllPages.length(), totalSize, "Writing data blocks...");
    }

    return SUCCESS;
}

bool PN532::write_mifare_classic_data_block(int block, String data) {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return false;
    data.replace(" ", "");
    byte size = data.length() / 2;
    byte buffer[size];

    if (size != 16) return false;

    for (size_t i = 0; i < data.length(); i += 2) {
        buffer[i / 2] = strtoul(data.substring(i, i + 2).c_str(), NULL, 16);
    }

    if (authenticate_mifare_classic(block) != SUCCESS) return false;

    return dev->mifareclassic_WriteDataBlock(block, buffer);
}

bool PN532::write_mifare_ultralight_data_block(int block, String data) {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return false;
    data.replace(" ", "");
    byte size = data.length() / 2;
    byte buffer[size];

    if (size != 4) return false;

    for (size_t i = 0; i < data.length(); i += 2) {
        buffer[i / 2] = strtoul(data.substring(i, i + 2).c_str(), NULL, 16);
    }

    return dev->ntag2xx_WritePage(block, buffer);
}

int PN532::write_felica_data_block(int block, String data) {
    (void)block;
    (void)data;
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    return FAILURE;
}

int PN532::erase_data_blocks() {
    bool blockWriteSuccess;

    switch (uid.sak) {
        case PICC_TYPE_MIFARE_MINI:
        case PICC_TYPE_MIFARE_1K:
        case PICC_TYPE_MIFARE_4K:
            for (byte i = 1; i < 64; i++) {
                if ((i + 1) % 4 == 0) continue;
                blockWriteSuccess =
                    write_mifare_classic_data_block(i, "00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00");
                if (!blockWriteSuccess) return FAILURE;
            }
            break;

        case PICC_TYPE_MIFARE_UL:
            blockWriteSuccess = write_mifare_ultralight_data_block(4, "03 00 FE 00");
            if (!blockWriteSuccess) return FAILURE;

            for (byte i = 5; i < 130; i++) {
                blockWriteSuccess = write_mifare_ultralight_data_block(i, "00 00 00 00");
                if (!blockWriteSuccess) return FAILURE;
            }
            break;

        default: break;
    }

    return SUCCESS;
}

int PN532::write_ndef_blocks() {
    Adafruit_PN532 *dev = asNfcPtr(nfc);
    if (!dev) return FAILURE;
    if (uid.sak != PICC_TYPE_MIFARE_UL) return TAG_NOT_MATCH;

    if (!rawNdefRecord.empty()) {
        if (rawNdefRecord.size() > 254) return FAILURE;
        size_t ndef_size = rawNdefRecord.size() + 3;
        size_t payload_size = ndef_size % 4 == 0 ? ndef_size : ndef_size + (4 - (ndef_size % 4));
        std::vector<uint8_t> ndef_payload(payload_size, 0);
        ndef_payload[0] = 0x03;
        ndef_payload[1] = static_cast<uint8_t>(rawNdefRecord.size());
        std::copy(rawNdefRecord.begin(), rawNdefRecord.end(), ndef_payload.begin() + 2);
        ndef_payload[ndef_size - 1] = 0xFE;

        for (size_t i = 0; i < payload_size; i += 4) {
            int block = 4 + (i / 4);
            if (!dev->ntag2xx_WritePage(block, ndef_payload.data() + i)) return FAILURE;
        }
        return SUCCESS;
    }

    byte ndef_size = ndefMessage.messageSize + 3;
    byte payload_size = ndef_size % 4 == 0 ? ndef_size : ndef_size + (4 - (ndef_size % 4));
    byte ndef_payload[payload_size];
    byte i;
    uint8_t success;

    ndef_payload[0] = ndefMessage.begin;
    ndef_payload[1] = ndefMessage.messageSize;
    ndef_payload[2] = ndefMessage.header;
    ndef_payload[3] = ndefMessage.tnf;
    ndef_payload[4] = ndefMessage.payloadSize;
    ndef_payload[5] = ndefMessage.payloadType;

    for (i = 0; i < ndefMessage.payloadSize; i++) { ndef_payload[i + 6] = ndefMessage.payload[i]; }

    ndef_payload[ndef_size - 1] = ndefMessage.end;

    if (payload_size > ndef_size) {
        for (i = ndef_size; i < payload_size; i++) { ndef_payload[i] = 0; }
    }

    for (int i = 0; i < payload_size; i += 4) {
        int block = 4 + (i / 4);
        success = dev->ntag2xx_WritePage(block, ndef_payload + i);
        if (!success) return FAILURE;
    }

    return SUCCESS;
}

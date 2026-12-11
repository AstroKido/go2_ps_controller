#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>
#include <driver/gpio.h>
#include <esp_system.h>
#include <math.h>
#include <soc/uart_reg.h>
#include <stdlib.h>

#include "config.h"
#include "go2_command.h"
#include "go2_sbus_mapper.h"
#include "periodic_scheduler.h"
#include "sbus_encoder.h"

class Go2Transport {
   public:
    virtual ~Go2Transport() = default;
    virtual const char* name() const = 0;
    virtual bool isDryRun() const = 0;
    virtual void sendCommand(const Go2Command& cmd) = 0;
};

struct SbusHwErrorCounts {
    volatile uint32_t parity = 0;
    volatile uint32_t frame = 0;
    volatile uint32_t fifoOvf = 0;
    volatile uint32_t bufFull = 0;
    volatile uint32_t brk = 0;

    void reset() {
        parity = 0;
        frame = 0;
        fifoOvf = 0;
        bufFull = 0;
        brk = 0;
    }

    uint32_t total() const {
        return parity + frame + fifoOvf + bufFull + brk;
    }
};

// Non-blocking concurrent DualSense + 50 Hz SBUS loopback validator.
// Runs directly inside production loop() with zero blocking diagnostic loops.
class ConcurrentSbusValidator {
   public:
    enum class Mode : uint8_t {
        IDLE = 0,
        RUNNING = 1,
        DRAINING = 2,
    };

    ~ConcurrentSbusValidator() { releaseBuffers(); }

    bool isActive() const { return mode_ != Mode::IDLE; }
    bool isRunning() const { return mode_ == Mode::RUNNING; }

    bool start(uint32_t durationSec, uint32_t nowUs, SbusHwErrorCounts* hwErrs) {
        if (durationSec < 1) durationSec = 1;
        if (durationSec > 300) durationSec = 300;
        releaseBuffers();

        targetFrames_ = durationSec * (1000000UL / go2cfg::kControlLoopPeriodUs);
        intervalCapacity_ = targetFrames_ + 16;
        intervalsUs_ = static_cast<uint32_t*>(malloc(intervalCapacity_ * sizeof(uint32_t)));
        if (!intervalsUs_) {
            Serial.println("[VAL] ERROR: Failed to allocate interval buffer");
            return false;
        }

        hwErrs_ = hwErrs;
        if (hwErrs_) hwErrs_->reset();

        // Clear UART2 RX and reset state
        while (Serial2.available() > 0) Serial2.read();
        rxIdx_ = 0;
        txQHead_ = 0;
        txQTail_ = 0;
        txQCount_ = 0;

        txFrames_ = 0;
        rxFramesOk_ = 0;
        corruptedFrames_ = 0;
        lostFrames_ = 0;
        syncErrors_ = 0;
        intervalCount_ = 0;
        firstIntervalUs_ = 0;
        missedDeadlinesStart_ = 0;

        txRxLatMinUs_ = 0xFFFFFFFFUL;
        txRxLatMaxUs_ = 0;
        txRxLatSumUs_ = 0;

        hidReports_ = 0;
        hidConnectedTicks_ = 0;
        hidLastReportUs_ = 0;
        hidIntervalMinUs_ = 0xFFFFFFFFUL;
        hidIntervalMaxUs_ = 0;
        hidIntervalSumUs_ = 0;
        hidIntervalCount_ = 0;
        hidMaxFreshnessMs_ = 0;

        stateTransitions_ = 0;
        autoArmViolations_ = 0;
        lastStateValid_ = false;

        startUs_ = nowUs;
        lastProgressUs_ = nowUs;
        heapStart_ = ESP.getFreeHeap();
        mode_ = Mode::RUNNING;

        Serial.println();
        Serial.println("============================================================");
        Serial.printf("[VAL] Concurrent DualSense + 50 Hz SBUS Loopback Validation STARTED\n");
        Serial.printf("[VAL] Duration: %lu s | Target frames: %lu @ 50 Hz (20,000 us)\n",
                      static_cast<unsigned long>(durationSec),
                      static_cast<unsigned long>(targetFrames_));
        Serial.printf("[VAL] NOTE: Frame intervals are ESP32 micros() SW timestamps;\n");
        Serial.printf("[VAL]       UART2 TX->RX loopback verifies HW 100k 8E2 INV framing.\n");
        Serial.printf("[VAL] Free heap: %lu B (interval buf: %lu B)\n",
                      static_cast<unsigned long>(heapStart_),
                      static_cast<unsigned long>(intervalCapacity_ * sizeof(uint32_t)));
        Serial.println("============================================================");
        return true;
    }

    void resetStartTime(uint32_t nowUs) {
        startUs_ = nowUs;
        lastProgressUs_ = nowUs;
    }

    void setMissedDeadlinesBaseline(uint32_t baseline) { missedDeadlinesStart_ = baseline; }

    void recordHidReport(uint32_t nowUs) {
        if (mode_ != Mode::RUNNING) return;
        hidReports_++;
        if (hidLastReportUs_ != 0) {
            const uint32_t dt = nowUs - hidLastReportUs_;
            if (dt < hidIntervalMinUs_) hidIntervalMinUs_ = dt;
            if (dt > hidIntervalMaxUs_) hidIntervalMaxUs_ = dt;
            hidIntervalSumUs_ += dt;
            hidIntervalCount_++;
        }
        hidLastReportUs_ = nowUs;
    }

    void resetHidTimingOnDisconnect() {
        hidLastReportUs_ = 0;
    }

    // Called from production 50 Hz tick immediately after Serial2.write(pkt, 25)
    void onTxFrame(uint32_t txUs,
                   bool hasInterval,
                   uint32_t intervalUs,
                   const uint8_t pkt[sbus::kFrameSize],
                   const Go2Command& cmd,
                   bool inputConnected,
                   uint32_t inputFreshnessMs) {
        if (mode_ != Mode::RUNNING) return;

        txFrames_++;
        if (hasInterval) {
            if (intervalCount_ == 0) {
                firstIntervalUs_ = intervalUs;
            }
            if (intervalCount_ < intervalCapacity_) {
                intervalsUs_[intervalCount_++] = intervalUs;
            }
        }

        if (inputConnected) {
            hidConnectedTicks_++;
            if (inputFreshnessMs > hidMaxFreshnessMs_) {
                hidMaxFreshnessMs_ = inputFreshnessMs;
            }
        }

        // Track safety state transitions & check for illegal automatic rearming
        if (!lastStateValid_) {
            lastStateValid_ = true;
            lastState_ = cmd.state;
        } else if (cmd.state != lastState_) {
            stateTransitions_++;
            // Illegal automatic arm: jumping straight from DISCONNECTED_FAILSAFE into ARMED_*
            if (lastState_ == SafetyState::DISCONNECTED_FAILSAFE &&
                (cmd.state == SafetyState::ARMED_IDLE || cmd.state == SafetyState::ARMED_ACTIVE)) {
                autoArmViolations_++;
            }
            Serial.printf("[VAL:STATE] t=%.2fs frame=%lu %s -> %s (act=%s fs=%d)\n",
                          static_cast<double>(txUs - startUs_) / 1000000.0,
                          static_cast<unsigned long>(txFrames_),
                          safetyStateToString(lastState_),
                          safetyStateToString(cmd.state),
                          go2ActionToString(cmd.action),
                          cmd.failsafe ? 1 : 0);
            lastState_ = cmd.state;
        }

        // Enqueue expected TX frame for non-blocking RX loopback matching
        if (txQCount_ >= kTxQueueSize) {
            // Oldest TX frame never received
            txQHead_ = (txQHead_ + 1) % kTxQueueSize;
            txQCount_--;
            lostFrames_++;
        }
        TxSlot& slot = txQueue_[txQTail_];
        slot.txUs = txUs;
        slot.seq = cmd.seq;
        memcpy(slot.pkt, pkt, sbus::kFrameSize);
        txQTail_ = (txQTail_ + 1) % kTxQueueSize;
        txQCount_++;

        // Concise progress print every 10 seconds (~85 bytes -> <8 ms non-blocking in 256B TX buf)
        if ((txUs - lastProgressUs_) >= 10000000UL && txFrames_ < targetFrames_) {
            lastProgressUs_ = txUs;
            Serial.printf("[VAL:PROG] t=%.1fs tx=%lu/%lu rx_ok=%lu corr=%lu lost=%lu hw_err=%lu hid=%lu state=%s\n",
                          static_cast<double>(txUs - startUs_) / 1000000.0,
                          static_cast<unsigned long>(txFrames_),
                          static_cast<unsigned long>(targetFrames_),
                          static_cast<unsigned long>(rxFramesOk_),
                          static_cast<unsigned long>(corruptedFrames_),
                          static_cast<unsigned long>(lostFrames_),
                          static_cast<unsigned long>(hwErrs_ ? hwErrs_->total() : 0),
                          static_cast<unsigned long>(hidReports_),
                          safetyStateToString(cmd.state));
        }

        if (txFrames_ >= targetFrames_) {
            mode_ = Mode::DRAINING;
            drainStartUs_ = txUs;
            endUs_ = txUs;
        }
    }

    // Called continuously from loop() (non-blocking) to parse RX2 loopback frames.
    // Returns true once when a run finishes and its report has been printed.
    bool pollRx(uint32_t nowUs, uint32_t currentMissedDeadlines) {
        if (mode_ == Mode::IDLE) return false;

        // Drain UART2 RX FIFO asynchronously
        while (Serial2.available() > 0) {
            const uint8_t b = static_cast<uint8_t>(Serial2.read());
            if (rxIdx_ == 0) {
                if (b != sbus::kHeaderByte) {
                    syncErrors_++;
                    continue;
                }
            }
            rxBuf_[rxIdx_++] = b;
            if (rxIdx_ == sbus::kFrameSize) {
                verifyReceivedFrame(nowUs);
                rxIdx_ = 0;
            }
        }

        // Expire any TX frames stuck in queue > 15 ms (wire time is 3.0 ms)
        while (txQCount_ > 0) {
            const uint32_t ageUs = nowUs - txQueue_[txQHead_].txUs;
            if (ageUs > 15000UL) {
                txQHead_ = (txQHead_ + 1) % kTxQueueSize;
                txQCount_--;
                lostFrames_++;
            } else {
                break;
            }
        }

        if (mode_ == Mode::DRAINING) {
            if (txQCount_ == 0 || (nowUs - drainStartUs_) >= 20000UL) {
                // Account for any still-unreceived tail frames
                lostFrames_ += txQCount_;
                txQCount_ = 0;
                printFinalReport(currentMissedDeadlines);
                mode_ = Mode::IDLE;
                releaseBuffers();
                return true;
            }
        }
        return false;
    }

    void stopNow(uint32_t nowUs, uint32_t currentMissedDeadlines) {
        if (mode_ == Mode::IDLE) return;
        endUs_ = nowUs;
        // Brief flush for in-flight frame
        const uint32_t flushDeadline = micros() + 6000UL;
        while (txQCount_ > 0 && static_cast<int32_t>(flushDeadline - micros()) > 0) {
            while (Serial2.available() > 0) {
                const uint8_t b = static_cast<uint8_t>(Serial2.read());
                if (rxIdx_ == 0 && b != sbus::kHeaderByte) {
                    syncErrors_++;
                    continue;
                }
                rxBuf_[rxIdx_++] = b;
                if (rxIdx_ == sbus::kFrameSize) {
                    verifyReceivedFrame(micros());
                    rxIdx_ = 0;
                }
            }
        }
        lostFrames_ += txQCount_;
        txQCount_ = 0;
        printFinalReport(currentMissedDeadlines);
        mode_ = Mode::IDLE;
        releaseBuffers();
    }

   private:
    struct TxSlot {
        uint32_t txUs;
        uint32_t seq;
        uint8_t pkt[sbus::kFrameSize];
    };

    static constexpr size_t kTxQueueSize = 16;

    static int cmpUint32(const void* a, const void* b) {
        const uint32_t va = *static_cast<const uint32_t*>(a);
        const uint32_t vb = *static_cast<const uint32_t*>(b);
        return (va < vb) ? -1 : ((va > vb) ? 1 : 0);
    }

    void verifyReceivedFrame(uint32_t nowUs) {
        sbus::Frame rxFrame{};
        if (!sbus::decode(rxBuf_, rxFrame)) {
            corruptedFrames_++;
            return;
        }
        if (txQCount_ == 0) {
            corruptedFrames_++;
            return;
        }

        const TxSlot& exp = txQueue_[txQHead_];
        txQHead_ = (txQHead_ + 1) % kTxQueueSize;
        txQCount_--;

        sbus::Frame txFrame{};
        const bool txDecOk = sbus::decode(exp.pkt, txFrame);
        bool match = txDecOk && (memcmp(exp.pkt, rxBuf_, sbus::kFrameSize) == 0) &&
                     (rxFrame.ch17 == txFrame.ch17) &&
                     (rxFrame.ch18 == txFrame.ch18) &&
                     (rxFrame.lostFrame == txFrame.lostFrame) &&
                     (rxFrame.failsafe == txFrame.failsafe);
        for (size_t c = 0; c < sbus::kNumChannels && match; ++c) {
            if (rxFrame.ch[c] != txFrame.ch[c]) match = false;
        }

        if (match) {
            rxFramesOk_++;
            const uint32_t latUs = nowUs - exp.txUs;
            if (latUs < txRxLatMinUs_) txRxLatMinUs_ = latUs;
            if (latUs > txRxLatMaxUs_) txRxLatMaxUs_ = latUs;
            txRxLatSumUs_ += latUs;
        } else {
            corruptedFrames_++;
        }
    }

    void printFinalReport(uint32_t currentMissedDeadlines) {
        const uint32_t missedDelta = currentMissedDeadlines - missedDeadlinesStart_;
        const double elapsedSec = static_cast<double>(endUs_ - startUs_) / 1000000.0;
        const uint32_t heapEnd = ESP.getFreeHeap();
        const uint32_t hwErrTotal = hwErrs_ ? hwErrs_->total() : 0;

        // Compute exact mean, stddev, min, P50, P95, P99, max over ALL recorded intervals
        double meanUs = 0.0;
        double stddevUs = 0.0;
        uint32_t minUs = 0, p50Us = 0, p95Us = 0, p99Us = 0, maxUs = 0;

        if (intervalCount_ > 0 && intervalsUs_) {
            double sum = 0.0;
            for (uint32_t i = 0; i < intervalCount_; ++i) {
                sum += static_cast<double>(intervalsUs_[i]);
            }
            meanUs = sum / static_cast<double>(intervalCount_);

            double varSum = 0.0;
            for (uint32_t i = 0; i < intervalCount_; ++i) {
                const double d = static_cast<double>(intervalsUs_[i]) - meanUs;
                varSum += d * d;
            }
            stddevUs = sqrt(varSum / static_cast<double>(intervalCount_));

            qsort(intervalsUs_, intervalCount_, sizeof(uint32_t), cmpUint32);
            minUs = intervalsUs_[0];
            maxUs = intervalsUs_[intervalCount_ - 1];
            p50Us = intervalsUs_[static_cast<uint32_t>(0.50 * (intervalCount_ - 1))];
            p95Us = intervalsUs_[static_cast<uint32_t>(0.95 * (intervalCount_ - 1))];
            p99Us = intervalsUs_[static_cast<uint32_t>(0.99 * (intervalCount_ - 1))];
        }

        const double connectedSec = static_cast<double>(hidConnectedTicks_) * 0.020;
        const double hidRateHz = (connectedSec > 0.05) ? (hidReports_ / connectedSec) : 0.0;
        const double hidAvgUs = (hidIntervalCount_ > 0)
                                    ? (static_cast<double>(hidIntervalSumUs_) / hidIntervalCount_)
                                    : 0.0;
        const double latAvgUs = (rxFramesOk_ > 0)
                                    ? (static_cast<double>(txRxLatSumUs_) / rxFramesOk_)
                                    : 0.0;

        const bool framesExact = (txFrames_ == targetFrames_) && (rxFramesOk_ == targetFrames_);
        const bool zeroLoss = (corruptedFrames_ == 0) && (lostFrames_ == 0) &&
                              (syncErrors_ == 0) && (hwErrTotal == 0);
        const bool p99Ok = (p99Us >= 19000UL) && (p99Us <= 21000UL);
        const bool maxOk = (maxUs <= 25000UL);
        const bool firstOk = (firstIntervalUs_ >= 19000UL) && (firstIntervalUs_ <= 21000UL);
        const bool autoArmOk = (autoArmViolations_ == 0);
        // Check illegal jump from DISCONNECTED_FAILSAFE -> CONNECTED_DISARMED/ARMED_* without ESTOP_LATCHED
        const bool overallPass = framesExact && zeroLoss && p99Ok && maxOk && firstOk && autoArmOk;

        Serial.println();
        Serial.println("================ CONCURRENT VALIDATION REPORT ================");
        Serial.printf("Duration:     %.3f s | Target frames: %lu\n",
                      elapsedSec, static_cast<unsigned long>(targetFrames_));
        Serial.printf("Frames:       tx=%lu rx_ok=%lu corrupted=%lu lost=%lu sync_err=%lu\n",
                      static_cast<unsigned long>(txFrames_),
                      static_cast<unsigned long>(rxFramesOk_),
                      static_cast<unsigned long>(corruptedFrames_),
                      static_cast<unsigned long>(lostFrames_),
                      static_cast<unsigned long>(syncErrors_));
        Serial.printf("UART2 HW:     total=%lu (parity=%lu frame=%lu fifo_ovf=%lu buf_full=%lu break=%lu)\n",
                      static_cast<unsigned long>(hwErrTotal),
                      static_cast<unsigned long>(hwErrs_ ? hwErrs_->parity : 0),
                      static_cast<unsigned long>(hwErrs_ ? hwErrs_->frame : 0),
                      static_cast<unsigned long>(hwErrs_ ? hwErrs_->fifoOvf : 0),
                      static_cast<unsigned long>(hwErrs_ ? hwErrs_->bufFull : 0),
                      static_cast<unsigned long>(hwErrs_ ? hwErrs_->brk : 0));
        Serial.printf("SW Interval:  N=%lu | first=%lu us | min=%lu us | mean=%.2f us | std=%.2f us\n",
                      static_cast<unsigned long>(intervalCount_),
                      static_cast<unsigned long>(firstIntervalUs_),
                      static_cast<unsigned long>(minUs),
                      meanUs,
                      stddevUs);
        Serial.printf("SW Percentiles: P50=%lu us | P95=%lu us | P99=%lu us | max=%lu us | missed=%lu\n",
                      static_cast<unsigned long>(p50Us),
                      static_cast<unsigned long>(p95Us),
                      static_cast<unsigned long>(p99Us),
                      static_cast<unsigned long>(maxUs),
                      static_cast<unsigned long>(missedDelta));
        Serial.printf("SW TX->RX:    min=%lu us | avg=%.1f us | max=%lu us (UART2 loopback)\n",
                      static_cast<unsigned long>(rxFramesOk_ > 0 ? txRxLatMinUs_ : 0),
                      latAvgUs,
                      static_cast<unsigned long>(txRxLatMaxUs_));
        Serial.printf("DualSense HID: reports=%lu | conn_time=%.2fs | rate=%.1f Hz | avg_dt=%.1f us | max_age=%lu ms\n",
                      static_cast<unsigned long>(hidReports_),
                      connectedSec,
                      hidRateHz,
                      hidAvgUs,
                      static_cast<unsigned long>(hidMaxFreshnessMs_));
        Serial.printf("Safety FSM:   transitions=%lu | auto_arm_violations=%lu\n",
                      static_cast<unsigned long>(stateTransitions_),
                      static_cast<unsigned long>(autoArmViolations_));
        Serial.printf("System:       reset_reason=%d | uptime=%lu ms | heap=%lu -> %lu B\n",
                      static_cast<int>(esp_reset_reason()),
                      static_cast<unsigned long>(millis()),
                      static_cast<unsigned long>(heapStart_),
                      static_cast<unsigned long>(heapEnd));
        Serial.printf("Acceptance:   frames=%s zero_loss=%s first_int=%s p99_19_21=%s max_le_25=%s no_auto_arm=%s\n",
                      framesExact ? "PASS" : "FAIL",
                      zeroLoss ? "PASS" : "FAIL",
                      firstOk ? "PASS" : "FAIL",
                      p99Ok ? "PASS" : "FAIL",
                      maxOk ? "PASS" : "FAIL",
                      autoArmOk ? "PASS" : "FAIL");
        Serial.printf("VAL_RESULT:   %s\n", overallPass ? "PASS" : "FAIL");
        Serial.println("==============================================================");
    }

    void releaseBuffers() {
        if (intervalsUs_) {
            free(intervalsUs_);
            intervalsUs_ = nullptr;
        }
        intervalCapacity_ = 0;
    }

    Mode mode_ = Mode::IDLE;
    SbusHwErrorCounts* hwErrs_ = nullptr;

    uint32_t targetFrames_ = 0;
    uint32_t startUs_ = 0;
    uint32_t endUs_ = 0;
    uint32_t drainStartUs_ = 0;
    uint32_t lastProgressUs_ = 0;
    uint32_t heapStart_ = 0;
    uint32_t missedDeadlinesStart_ = 0;

    uint32_t txFrames_ = 0;
    uint32_t rxFramesOk_ = 0;
    uint32_t corruptedFrames_ = 0;
    uint32_t lostFrames_ = 0;
    uint32_t syncErrors_ = 0;

    uint32_t* intervalsUs_ = nullptr;
    uint32_t intervalCapacity_ = 0;
    uint32_t intervalCount_ = 0;
    uint32_t firstIntervalUs_ = 0;

    uint32_t txRxLatMinUs_ = 0xFFFFFFFFUL;
    uint32_t txRxLatMaxUs_ = 0;
    uint64_t txRxLatSumUs_ = 0;

    uint32_t hidReports_ = 0;
    uint32_t hidConnectedTicks_ = 0;
    uint32_t hidLastReportUs_ = 0;
    uint32_t hidIntervalMinUs_ = 0xFFFFFFFFUL;
    uint32_t hidIntervalMaxUs_ = 0;
    uint64_t hidIntervalSumUs_ = 0;
    uint32_t hidIntervalCount_ = 0;
    uint32_t hidMaxFreshnessMs_ = 0;

    uint32_t stateTransitions_ = 0;
    uint32_t autoArmViolations_ = 0;
    bool lastStateValid_ = false;
    SafetyState lastState_ = SafetyState::DISCONNECTED_FAILSAFE;

    uint8_t rxBuf_[sbus::kFrameSize]{};
    size_t rxIdx_ = 0;
    TxSlot txQueue_[kTxQueueSize]{};
    size_t txQHead_ = 0;
    size_t txQTail_ = 0;
    size_t txQCount_ = 0;
};

// SBUS transport with hardware inverted UART2 (100000 8E2) + USB Serial debug telemetry.
// Hardware TX starts GATED OFF (SBUS_DRY_RUN) while Unitree Go2 Pro is disconnected.
class SbusGo2Transport : public Go2Transport {
   public:
    void begin() {
        configureSbusUart2(true);
        sbusMapper_.reset();
        lastFrame_.setAllNeutral();
        lastFrame_.failsafe = true;
        lastFrame_.lostFrame = true;
        lastFrame_.ch[4] = sbus::kGo2Min;
        lastFrame_.ch[5] = sbus::kGo2Min;
        sbus::encode(lastFrame_, lastPacket_);
        txEnabled_ = go2cfg::kSbusTxEnabledAtBoot;
    }

    const char* name() const override {
        if (validator_.isActive()) return "SBUS_LOOPBACK_VAL";
        return txEnabled_ ? "SBUS_UART2_LIVE" : "SBUS_DRY_RUN";
    }
    bool isDryRun() const override { return !txEnabled_ && !validator_.isActive(); }

    void setTxEnabled(bool enabled) { txEnabled_ = enabled; }
    bool txEnabled() const { return txEnabled_; }

    void setHumanStream(bool enabled) { humanStream_ = enabled; }
    void setJsonStream(bool enabled) { jsonStream_ = enabled; }
    void setSbusHexStream(bool enabled) { sbusHexStream_ = enabled; }
    bool humanStreamEnabled() const { return humanStream_; }
    bool jsonStreamEnabled() const { return jsonStream_; }
    bool sbusHexStreamEnabled() const { return sbusHexStream_; }

    void setProfile(SbusChannelProfile profile) { sbusMapper_.setProfile(profile); }
    SbusChannelProfile profile() const { return sbusMapper_.profile(); }

    const sbus::Frame& lastFrame() const { return lastFrame_; }
    const uint8_t* lastPacket() const { return lastPacket_; }
    uint32_t txFrameCount() const { return txFrameCount_; }
    SbusHwErrorCounts& hwErrors() { return hwErrs_; }
    ConcurrentSbusValidator& validator() { return validator_; }

    void sendCommand(const Go2Command& cmd) override {
        sendCommandTimed(cmd, micros(), false, 0, false, 0);
    }

    void sendCommandTimed(const Go2Command& cmd,
                          uint32_t txUs,
                          bool hasInterval,
                          uint32_t intervalUs,
                          bool inputConnected,
                          uint32_t inputFreshnessMs) {
        lastFrame_ = sbusMapper_.buildFrame(cmd);
        sbus::encode(lastFrame_, lastPacket_);

        const bool validationActive = validator_.isRunning();
        if (txEnabled_ || validationActive) {
            Serial2.write(lastPacket_, sbus::kFrameSize);
            txFrameCount_++;
        }

        if (validationActive) {
            validator_.onTxFrame(txUs, hasInterval, intervalUs, lastPacket_, cmd,
                                 inputConnected, inputFreshnessMs);
            lastCmd_ = cmd;
            return;
        }

        const bool hasDiscreteAction = (cmd.action != Go2Action::NONE);
        const bool stateChanged =
            (cmd.state != lastCmd_.state) ||
            (cmd.gear != lastCmd_.gear) ||
            (cmd.controllerConnected != lastCmd_.controllerConnected);

        const uint32_t now = cmd.timestampMs;
        const bool periodicDue = (now - lastEmitMs_) >= go2cfg::kTelemetryPeriodMs;

        if (hasDiscreteAction || stateChanged) {
            if (jsonStream_) {
                printJson(cmd, lastFrame_, txEnabled_);
            } else {
                printHuman(cmd, lastFrame_, txEnabled_, "EVENT");
            }
            if (sbusHexStream_) {
                printSbusHex(lastPacket_, lastFrame_);
            }
            lastEmitMs_ = now;
        } else if (periodicDue && (humanStream_ || jsonStream_ || sbusHexStream_)) {
            if (jsonStream_) {
                printJson(cmd, lastFrame_, txEnabled_);
            }
            if (humanStream_) {
                printHuman(cmd, lastFrame_, txEnabled_, "STREAM");
            }
            if (sbusHexStream_) {
                printSbusHex(lastPacket_, lastFrame_);
            }
            lastEmitMs_ = now;
        }

        lastCmd_ = cmd;
    }

    // Verify silicon UART2 100k 8E2 inverted configuration + polarity negative control.
    // Bench-only diagnostic: refuses to run if live SBUS TX is enabled.
    bool verifyUart2ConfigAndPolarity() {
        if (txEnabled_) {
            Serial.println("[LOOPBACK] REFUSED: Disable live SBUS TX ('sbus tx off') first.");
            return false;
        }
        configureSbusUart2(true);
        delay(5);
        drainRx();

        const uint32_t conf0 = REG_READ(UART_CONF0_REG(2));
        const uint32_t rs485Conf = REG_READ(UART_RS485_CONF_REG(2));
        const uint32_t clkdivReg = REG_READ(UART_CLKDIV_REG(2));
        const uint32_t clkdivInt = (clkdivReg & UART_CLKDIV_M) >> UART_CLKDIV_S;
        const uint32_t clkdivFrag = (clkdivReg & UART_CLKDIV_FRAG_M) >> UART_CLKDIV_FRAG_S;
        const uint32_t bitNum = (conf0 & UART_BIT_NUM_M) >> UART_BIT_NUM_S;
        const uint32_t parityEn = (conf0 & UART_PARITY_EN_M) >> UART_PARITY_EN_S;
        const uint32_t parityOdd = (conf0 & UART_PARITY_M) >> UART_PARITY_S;
        const uint32_t stopBits = (conf0 & UART_STOP_BIT_NUM_M) >> UART_STOP_BIT_NUM_S;
        const uint32_t dl1En = (rs485Conf & UART_DL1_EN_M) >> UART_DL1_EN_S;
        const bool twoStopBitsOk = (stopBits == 3) || (stopBits == 1 && dl1En == 1);
        const uint32_t txdInv = (conf0 & UART_TXD_INV_M) >> UART_TXD_INV_S;
        const uint32_t rxdInv = (conf0 & UART_RXD_INV_M) >> UART_RXD_INV_S;
        const double hwBaud = 80000000.0 / (static_cast<double>(clkdivInt) +
                                            static_cast<double>(clkdivFrag) / 16.0);

        const bool regOk = (bitNum == 3) && (parityEn == 1) && (parityOdd == 0) &&
                           twoStopBitsOk && (txdInv == 1) && (rxdInv == 1) &&
                           (clkdivInt == 800) && (clkdivFrag == 0);

        Serial.printf("[LOOPBACK:REG] UART2 CONF0=0x%08lX RS485=0x%08lX CLKDIV=%lu.%lu -> hw_baud=%.2f\n",
                      static_cast<unsigned long>(conf0),
                      static_cast<unsigned long>(rs485Conf),
                      static_cast<unsigned long>(clkdivInt),
                      static_cast<unsigned long>(clkdivFrag),
                      hwBaud);
        Serial.printf("[LOOPBACK:REG] format=%ubit %s %s (stop_reg=%lu dl1_en=%lu) | TXD_INV=%lu RXD_INV=%lu -> %s\n",
                      static_cast<unsigned>(bitNum + 5),
                      parityEn ? (parityOdd ? "ODD" : "EVEN") : "NONE",
                      twoStopBitsOk ? "2STOP" : "OTHER",
                      static_cast<unsigned long>(stopBits),
                      static_cast<unsigned long>(dl1En),
                      static_cast<unsigned long>(txdInv),
                      static_cast<unsigned long>(rxdInv),
                      regOk ? "PASS" : "FAIL");

        const int idleInvertedLevel = gpio_get_level(static_cast<gpio_num_t>(go2cfg::kSbusRxPin));
        REG_CLR_BIT(UART_CONF0_REG(2), UART_TXD_INV);
        delay(2);
        const int idleNonInvertedLevel = gpio_get_level(static_cast<gpio_num_t>(go2cfg::kSbusRxPin));
        drainRx();
        hwErrs_.reset();

        uint32_t negValidFrames = 0;
        for (int k = 0; k < 5; ++k) {
            sbus::Frame f{};
            f.setAllNeutral();
            f.failsafe = true;
            f.lostFrame = true;
            f.ch[4] = sbus::kGo2Min;
            f.ch[5] = sbus::kGo2Min;
            uint8_t tx[sbus::kFrameSize];
            sbus::encode(f, tx);
            Serial2.write(tx, sbus::kFrameSize);
            Serial2.flush();
            delay(5);
            uint8_t rx[sbus::kFrameSize];
            size_t got = readExact(rx, sbus::kFrameSize, 6000);
            sbus::Frame dec{};
            if (got == sbus::kFrameSize && sbus::decode(rx, dec) &&
                memcmp(tx, rx, sbus::kFrameSize) == 0) {
                negValidFrames++;
            }
            drainRx();
        }
        const uint32_t negHwErrors = hwErrs_.total();

        configureSbusUart2(true);
        delay(2);
        const int idleRestoredLevel = gpio_get_level(static_cast<gpio_num_t>(go2cfg::kSbusRxPin));
        drainRx();
        hwErrs_.reset();

        const bool polarityOk = (idleInvertedLevel == 0) &&
                                (idleNonInvertedLevel == 1) &&
                                (idleRestoredLevel == 0) &&
                                (negValidFrames == 0);
        Serial.printf("[LOOPBACK:POL] idle(inv=1)=%d idle(tx_inv=0)=%d idle(restored)=%d | "
                      "mismatch_valid=%lu/5 mismatch_hw_errs=%lu -> %s\n",
                      idleInvertedLevel, idleNonInvertedLevel, idleRestoredLevel,
                      static_cast<unsigned long>(negValidFrames),
                      static_cast<unsigned long>(negHwErrors),
                      polarityOk ? "PASS" : "FAIL");
        return regOk && polarityOk;
    }

    static void printHuman(const Go2Command& cmd,
                           const sbus::Frame& f,
                           bool txLive,
                           const char* tag) {
        Serial.printf(
            "[%s:%s] seq=%lu state=%s gear=%s vx=%+.2f vy=%+.2f vyaw=%+.2f "
            "ch1..6=[%u,%u,%u,%u,%u,%u] fs=%d act=%s\n",
            txLive ? "SBUS-TX" : "DRY-RUN",
            tag,
            static_cast<unsigned long>(cmd.seq),
            safetyStateToString(cmd.state),
            go2GearToString(cmd.gear),
            cmd.vx,
            cmd.vy,
            cmd.vyaw,
            f.ch[0], f.ch[1], f.ch[2], f.ch[3], f.ch[4], f.ch[5],
            f.failsafe ? 1 : 0,
            go2ActionToString(cmd.action));
    }

    static void printSbusHex(const uint8_t pkt[sbus::kFrameSize], const sbus::Frame& f) {
        Serial.print("[SBUS-HEX] ");
        for (size_t i = 0; i < sbus::kFrameSize; ++i) {
            Serial.printf("%02X%s", pkt[i], (i + 1 < sbus::kFrameSize) ? " " : "");
        }
        Serial.printf(" | ch7..13=[%u,%u,%u,%u,%u,%u,%u] flags=0x%02X\n",
                      f.ch[6], f.ch[7], f.ch[8], f.ch[9], f.ch[10], f.ch[11], f.ch[12], pkt[23]);
    }

    static void printJson(const Go2Command& cmd, const sbus::Frame& f, bool txLive) {
        Serial.printf(
            "{\"type\":\"go2_sbus\",\"tx_live\":%s,\"seq\":%lu,\"ts\":%lu,"
            "\"state\":\"%s\",\"conn\":%s,\"armed\":%s,\"deadman\":%s,\"estop\":%s,"
            "\"failsafe\":%s,\"gear\":\"%s\",\"vx\":%.3f,\"vy\":%.3f,\"vyaw\":%.3f,"
            "\"pitch\":%.3f,\"action\":\"%s\",\"ch\":[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u]}\n",
            txLive ? "true" : "false",
            static_cast<unsigned long>(cmd.seq),
            static_cast<unsigned long>(cmd.timestampMs),
            safetyStateToString(cmd.state),
            cmd.controllerConnected ? "true" : "false",
            cmd.armed ? "true" : "false",
            cmd.deadmanHeld ? "true" : "false",
            cmd.estop ? "true" : "false",
            f.failsafe ? "true" : "false",
            go2GearToString(cmd.gear),
            cmd.vx, cmd.vy, cmd.vyaw, cmd.bodyPitch,
            go2ActionToString(cmd.action),
            f.ch[0], f.ch[1], f.ch[2], f.ch[3], f.ch[4], f.ch[5], f.ch[6], f.ch[7],
            f.ch[8], f.ch[9], f.ch[10], f.ch[11], f.ch[12], f.ch[13], f.ch[14], f.ch[15]);
    }

   private:
    void configureSbusUart2(bool invert) {
        Serial2.end();
        Serial2.setRxBufferSize(512);
        Serial2.begin(go2cfg::kSbusBaud, SERIAL_8E2, go2cfg::kSbusRxPin, go2cfg::kSbusTxPin, invert);
        Serial2.onReceiveError([this](hardwareSerial_error_t err) {
            switch (err) {
                case UART_PARITY_ERROR:      hwErrs_.parity++; break;
                case UART_FRAME_ERROR:       hwErrs_.frame++; break;
                case UART_FIFO_OVF_ERROR:    hwErrs_.fifoOvf++; break;
                case UART_BUFFER_FULL_ERROR: hwErrs_.bufFull++; break;
                case UART_BREAK_ERROR:       hwErrs_.brk++; break;
                default: break;
            }
        });
    }

    static void drainRx() {
        while (Serial2.available() > 0) {
            Serial2.read();
        }
    }

    static size_t readExact(uint8_t* dst, size_t len, uint32_t timeoutUs) {
        size_t got = 0;
        const uint32_t startUs = micros();
        while (got < len && (micros() - startUs) < timeoutUs) {
            const int avail = Serial2.available();
            if (avail > 0) {
                const size_t toRead = (static_cast<size_t>(avail) < (len - got))
                                          ? static_cast<size_t>(avail)
                                          : (len - got);
                got += Serial2.readBytes(dst + got, toRead);
            } else {
                delayMicroseconds(25);
            }
        }
        return got;
    }

    Go2SbusMapper sbusMapper_;
    sbus::Frame lastFrame_{};
    uint8_t lastPacket_[sbus::kFrameSize]{};
    SbusHwErrorCounts hwErrs_{};
    ConcurrentSbusValidator validator_;
    bool txEnabled_ = false;
    bool humanStream_ = false;
    bool jsonStream_ = false;
    bool sbusHexStream_ = false;
    uint32_t txFrameCount_ = 0;
    uint32_t lastEmitMs_ = 0;
    Go2Command lastCmd_{};
};

#ifndef SAFETY_MODES_HYUNDAI_SPAS_H
#define SAFETY_MODES_HYUNDAI_SPAS_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_SPAS_TX_MSGS(bus) \
  {0x165U, (bus), 24U, .check_relay = false}, \
  {0x16AU, (bus), 32U, .check_relay = false}, \
  {0x7B1U, (bus), 8U, .check_relay = false},

#define HYUNDAI_SPAS_STOCK_PERIOD_US 100000U
#define HYUNDAI_SPAS_STALK_TIMEOUT_US 500000U
#define HYUNDAI_SPAS_ACK_TIMEOUT_US 400000U
#define HYUNDAI_SPAS_WATCHDOG_US 1500000U
#define HYUNDAI_SPAS_LEASE_US 10000000U
#define HYUNDAI_SPAS_SYNC_STOCK_US 40000U
#define HYUNDAI_SPAS_SYNC_INTENT_US 35000U
#define HYUNDAI_SPAS_SYNC_GAP_US 200000U

static unsigned int hyundai_spas_bus(void) {
  return (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_camera_scc) ? 1U : 0U;
}

static bool hyundai_spas_can_tx(void) {
  return safety.controls_allowed && !safety.safety_rx_checks_invalid && !safety.relay_malfunction &&
         (safety.hyundai_spas.stalk_count >= 3U) && !safety.hyundai_spas.stalk_pressed &&
         (safety_get_ts_elapsed(safety_ts, safety.hyundai_spas.stalk_at) < HYUNDAI_SPAS_STALK_TIMEOUT_US);
}

static bool hyundai_spas_takeover_pending(void) {
  return (safety.hyundai_spas.phase >= HYUNDAI_SPAS_EXTENDED) && (safety.hyundai_spas.phase <= HYUNDAI_SPAS_ACTIVE);
}

static bool hyundai_spas_stock_ready(void) {
  bool ready = true;
  for (int i = 0; i < 2; i++) {
    ready = ready && (safety.hyundai_spas.rx_count[i] >= 10U) &&
            (safety_get_ts_elapsed(safety_ts, safety.hyundai_spas.rx_at[i]) < HYUNDAI_SPAS_STOCK_PERIOD_US);
  }
  return ready;
}

static bool hyundai_spas_checksum_valid(const CANPacket_t *msg) {
  return GET_BYTES_LE(msg, 0, 2) == hyundai_common_canfd_compute_checksum(msg);
}

static void hyundai_spas_rx_stock(const CANPacket_t *msg) {
  HyundaiSpasState *spas = &safety.hyundai_spas;
  const bool spas2 = msg->addr == 0x16AU;
  const int i = spas2 ? 1 : 0;
  const uint32_t age = safety_get_ts_elapsed(safety_ts, spas->rx_at[i]);
  const bool good_frame = (GET_LEN(msg) == (spas2 ? 32U : 24U)) && hyundai_spas_checksum_valid(msg);

  if (good_frame) {
    const uint8_t counter = msg->data[2];
    const bool advancing = (age < HYUNDAI_SPAS_STOCK_PERIOD_US) &&
                           (counter == (uint8_t)(spas->rx_counter[i] + 1U));
    spas->rx_count[i] = advancing ? safety_min_uint8(spas->rx_count[i] + 1U, 10U) : 1U;
    spas->rx_counter[i] = counter;
    if (spas2) {
      spas->stock_direction = msg->data[16] >> 5;
    }
  } else {
    spas->rx_count[i] = 0U;
  }
  // All stock traffic, even a frame with an invalid CRC, prevents a quiet bus.
  spas->rx_at[i] = safety_ts;
  if ((spas->phase == HYUNDAI_SPAS_ACTIVE) ||
      (hyundai_spas_takeover_pending() && (!good_frame || (spas->stock_direction != 0U)))) {
    spas->phase = HYUNDAI_SPAS_RESTORE;
  }
}

static void hyundai_spas_rx_stalk(const CANPacket_t *msg) {
  HyundaiSpasState *spas = &safety.hyundai_spas;
  if (GET_LEN(msg) == 8U) {
    uint8_t crc = 0U;
    for (int i = 1; i < 8; i++) {
      crc = crc8_update(crc, msg->data[i], 0x1DU);
    }
    if (msg->data[0] == (crc ^ 0x65U)) {
      spas->stalk_count = (safety_get_ts_elapsed(safety_ts, spas->stalk_at) < HYUNDAI_SPAS_STALK_TIMEOUT_US) ?
                          safety_min_uint8(spas->stalk_count + 1U, 3U) : 1U;
      spas->stalk_at = safety_ts;
      spas->stalk_pressed = ((msg->data[3] & 0x40U) != 0U) || ((msg->data[4] & 0x51U) != 0U);
    } else {
      spas->stalk_count = 0U;
    }
  } else {
    spas->stalk_count = 0U;
  }
}

static void hyundai_spas_rx_ack(const CANPacket_t *msg) {
  HyundaiSpasState *spas = &safety.hyundai_spas;
  const bool single_frame = (GET_LEN(msg) == 8U) && (msg->data[0] >= 2U) && (msg->data[0] <= 7U);
  if (single_frame && (safety_get_ts_elapsed(safety_ts, spas->phase_at) < HYUNDAI_SPAS_ACK_TIMEOUT_US)) {
    const uint8_t sid = msg->data[1];
    const uint8_t requested = msg->data[2];
    if ((spas->phase == HYUNDAI_SPAS_EXTENDED) && (sid == 0x50U) && (requested == 3U)) {
      spas->phase = HYUNDAI_SPAS_EXTENDED_ACK;
    } else if ((spas->phase == HYUNDAI_SPAS_DISABLE) && (sid == 0x68U) && (requested == 3U)) {
      spas->phase = HYUNDAI_SPAS_QUIET;
      spas->phase_at = safety_ts;
    } else if ((hyundai_spas_takeover_pending()) && (sid == 0x7FU)) {
      spas->phase = HYUNDAI_SPAS_RESTORE;
    } else if (((spas->phase == HYUNDAI_SPAS_RESTORE_ENABLE) && (sid == 0x68U) && (requested == 0U)) ||
               ((spas->phase == HYUNDAI_SPAS_RESTORE_STOCK) && (sid == 0x50U) && (requested == 1U))) {
      spas->restore_ack = true;
    } else {
    }
  }
}

static bool hyundai_spas_sync_ready(void) {
  const HyundaiSpasState *spas = &safety.hyundai_spas;
  return safety_setup.hyundai_canfd_spas_sync && hyundai_spas_can_tx() && !safety_redundancy_fault &&
         safety.vehicle_moving && !spas->sync_gas && !spas->sync_brake && !safety.steering_disengage &&
         spas->sync_mdps_ok && (safety_get_ts_elapsed(safety_ts, spas->sync_mdps_at) < HYUNDAI_SPAS_STOCK_PERIOD_US) &&
         spas->sync_pedals_seen[0] && spas->sync_pedals_seen[1] &&
         (safety_get_ts_elapsed(safety_ts, spas->sync_pedal_at[0]) < HYUNDAI_SPAS_STOCK_PERIOD_US) &&
         (safety_get_ts_elapsed(safety_ts, spas->sync_pedal_at[1]) < HYUNDAI_SPAS_STOCK_PERIOD_US) &&
         (safety_get_ts_elapsed(safety_ts, spas->sync_wheels_at) < HYUNDAI_SPAS_STOCK_PERIOD_US) &&
         (spas->stock_direction == 0U) && hyundai_spas_stock_ready() &&
         (safety_get_ts_elapsed(safety_ts, spas->rx_at[0]) < HYUNDAI_SPAS_SYNC_STOCK_US) &&
         (safety_get_ts_elapsed(safety_ts, spas->rx_at[1]) < HYUNDAI_SPAS_SYNC_STOCK_US);
}

static void hyundai_spas_rx_observe(const CANPacket_t *msg) {
  if ((safety_setup.hyundai_canfd_spas || safety_setup.hyundai_canfd_spas_sync) &&
      (msg->bus == hyundai_spas_bus()) && !msg->returned && !msg->rejected && !msg->extended) {
    HyundaiSpasState *spas = &safety.hyundai_spas;
    if ((msg->addr == 0x165U) || (msg->addr == 0x16AU)) {
      hyundai_spas_rx_stock(msg);
    } else if (msg->addr == 0x3C1U) {
      hyundai_spas_rx_stalk(msg);
    } else if (safety_setup.hyundai_canfd_spas && (msg->addr == 0x7B9U)) {
      hyundai_spas_rx_ack(msg);
    } else {
    }

    if (spas->sync_pending && (!hyundai_spas_sync_ready() ||
        (safety_get_ts_elapsed(safety_ts, spas->sync_requested_at) >= HYUNDAI_SPAS_SYNC_INTENT_US))) {
      spas->sync_pending = false;
    }
    if (hyundai_spas_takeover_pending() && !hyundai_spas_can_tx()) {
      spas->phase = HYUNDAI_SPAS_RESTORE;
    }
    if ((spas->phase == HYUNDAI_SPAS_RESTORE_STOCK) && spas->restore_ack && hyundai_spas_stock_ready()) {
      spas->phase = HYUNDAI_SPAS_IDLE;
    }
  }
}

static bool hyundai_spas_tx_diagnostic(const CANPacket_t *msg) {
  HyundaiSpasState *spas = &safety.hyundai_spas;
  const uint32_t phase_age = safety_get_ts_elapsed(safety_ts, spas->phase_at);
  const uint32_t keepalive_age = safety_get_ts_elapsed(safety_ts, spas->keepalive_at);
  const uint64_t command = GET_BYTES_64_LE(msg, 0, 8);
  bool allowed = false;

  if (command == 0x0000000000031002ULL) {  // extended session request
    allowed = (spas->phase == HYUNDAI_SPAS_IDLE) && hyundai_spas_can_tx() &&
              hyundai_spas_stock_ready() && (spas->stock_direction == 0U);
    if (allowed) {
      spas->phase = HYUNDAI_SPAS_EXTENDED;
      spas->phase_at = safety_ts;
      spas->started_at = safety_ts;
      spas->keepalive_at = safety_ts;
      spas->tx_direction = 0U;
      spas->restore_attempts = 0U;
      spas->tx_seen[0] = false;
      spas->tx_seen[1] = false;
    }
  } else if (command == 0x0000000001032803ULL) {  // disable normal communication with positive ACK
    allowed = (spas->phase == HYUNDAI_SPAS_EXTENDED_ACK) && (phase_age < HYUNDAI_SPAS_ACK_TIMEOUT_US) &&
              hyundai_spas_can_tx() && hyundai_spas_stock_ready() && (spas->stock_direction == 0U);
    if (allowed) {
      spas->phase = HYUNDAI_SPAS_DISABLE;
      spas->phase_at = safety_ts;
    }
  } else if (command == 0x0000000001002803ULL) {  // re-enable normal communication
    const bool retry = (spas->phase == HYUNDAI_SPAS_RESTORE_STOCK) && (phase_age >= 1000000U);
    allowed = (spas->restore_attempts < 3U) &&
              (retry || hyundai_spas_takeover_pending() || (spas->phase == HYUNDAI_SPAS_RESTORE));
    if (allowed) {
      spas->phase = HYUNDAI_SPAS_RESTORE_ENABLE;
      spas->phase_at = safety_ts;
      spas->restore_ack = false;
      spas->restore_attempts++;
    }
  } else if (command == 0x0000000000011002ULL) {  // restore default session
    allowed = (spas->phase == HYUNDAI_SPAS_RESTORE_ENABLE) &&
              (spas->restore_ack || (phase_age >= HYUNDAI_SPAS_ACK_TIMEOUT_US));
    if (allowed) {
      spas->phase = HYUNDAI_SPAS_RESTORE_STOCK;
      spas->phase_at = safety_ts;
    }
  } else if (command == 0x0000000000803E02ULL) {  // tester present during an active lease
    allowed = (spas->phase == HYUNDAI_SPAS_ACTIVE) && hyundai_spas_can_tx() &&
              (keepalive_age >= 500000U) && (keepalive_age < HYUNDAI_SPAS_WATCHDOG_US) &&
              (safety_get_ts_elapsed(safety_ts, spas->started_at) < HYUNDAI_SPAS_LEASE_US);
    if (allowed) {
      spas->keepalive_at = safety_ts;
    }
  } else {
  }
  return allowed;
}

static bool hyundai_spas_tx_indicator(const CANPacket_t *msg) {
  HyundaiSpasState *spas = &safety.hyundai_spas;
  const bool spas2 = msg->addr == 0x16AU;
  const int i = spas2 ? 1 : 0;
  const uint32_t quiet_age = safety_get_ts_elapsed(safety_ts, spas->phase_at);
  const bool quiet = (safety_get_ts_elapsed(safety_ts, spas->rx_at[0]) >= HYUNDAI_SPAS_STOCK_PERIOD_US) &&
                     (safety_get_ts_elapsed(safety_ts, spas->rx_at[1]) >= HYUNDAI_SPAS_STOCK_PERIOD_US);
  const bool guarded = hyundai_spas_can_tx() && quiet &&
                       (safety_get_ts_elapsed(safety_ts, spas->started_at) < HYUNDAI_SPAS_LEASE_US) &&
                       (safety_get_ts_elapsed(safety_ts, spas->keepalive_at) < HYUNDAI_SPAS_WATCHDOG_US);
  const bool ack_quiet = (spas->phase == HYUNDAI_SPAS_QUIET) && (quiet_age >= HYUNDAI_SPAS_STOCK_PERIOD_US) &&
                         (quiet_age < HYUNDAI_SPAS_STALK_TIMEOUT_US);
  bool allowed = guarded && (ack_quiet || (spas->phase == HYUNDAI_SPAS_ACTIVE));

  if (allowed) {
    const uint8_t direction = spas2 ? msg->data[16] : 0U;
    allowed = hyundai_spas_checksum_valid(msg) &&
              ((direction == 0U) || (direction == 0x60U) || (direction == 0x80U)) &&
              ((direction == 0U) || (spas->tx_direction == 0U) || (direction == spas->tx_direction));
    for (uint32_t j = 3U; j < GET_LEN(msg); j++) {
      if (!(spas2 && (j == 16U)) && (msg->data[j] != 0U)) {
        allowed = false;
      }
    }
    if (spas->tx_seen[i]) {
      const uint32_t tx_gap = safety_get_ts_elapsed(safety_ts, spas->tx_at[i]);
      allowed = allowed && (tx_gap >= 15000U) && (tx_gap < 200000U);
    }
    const uint8_t previous_counter = spas->tx_seen[i] ? spas->tx_counter[i] : spas->rx_counter[i];
    allowed = allowed && (msg->data[2] == (uint8_t)(previous_counter + 1U));
    if (allowed) {
      if (ack_quiet) {
        spas->keepalive_at = safety_ts;
      }
      spas->phase = HYUNDAI_SPAS_ACTIVE;
      spas->tx_seen[i] = true;
      spas->tx_at[i] = safety_ts;
      spas->tx_counter[i] = msg->data[2];
      if (direction != 0U) {
        spas->tx_direction = direction;
      }
    }
  }
  return allowed;
}

// The host packet is a local intent only. A neutral intent cancels it even
// during disengagement. Never store a host payload for later transmission.
static bool hyundai_spas_defer(const CANPacket_t *msg, bool packet_valid) {
  HyundaiSpasState *spas = &safety.hyundai_spas;
  bool valid = packet_valid && safety_setup.hyundai_canfd_spas_sync && msg_matches(msg, 0x16AU, 0U, 32U) &&
               !msg->extended && !msg->returned && !msg->rejected && hyundai_spas_checksum_valid(msg);
  spas->sync_pending = false;
  if (valid) {
    const uint8_t direction = msg->data[16];
    valid = (direction == 0U) || (direction == 0x60U) || (direction == 0x80U);
    for (uint32_t i = 3U; i < 32U; i++) {
      if ((i != 16U) && (msg->data[i] != 0U)) {
        valid = false;
      }
    }
    if (valid && (direction != 0U) && hyundai_spas_sync_ready() && (msg->data[2] == spas->rx_counter[1])) {
      const bool new_lease = (spas->tx_direction == 0U) ||
                             (safety_get_ts_elapsed(safety_ts, spas->sync_requested_at) >= HYUNDAI_SPAS_SYNC_GAP_US);
      if (new_lease) {
        spas->started_at = safety_ts;
        spas->tx_direction = direction;
      }
      spas->sync_requested_at = safety_ts;
      spas->sync_counter = msg->data[2];
      spas->sync_pending = (direction == spas->tx_direction) &&
                           (safety_get_ts_elapsed(safety_ts, spas->started_at) < HYUNDAI_SPAS_LEASE_US);
    }
  }
  return valid;
}

// Consume an intent once, on the next neutral, continuous SPAS2 only. Copy
// every unrelated stock bit, including the low five bits of the lamp byte.
static bool hyundai_spas_response(const CANPacket_t *msg, CANPacket_t *response) {
  HyundaiSpasState *spas = &safety.hyundai_spas;
  bool respond = false;
  if (spas->sync_pending && (msg->bus == 0U) && !msg->returned && !msg->rejected && !msg->extended) {
    spas->sync_pending = false;
    respond = msg_matches(msg, 0x16AU, 0U, 32U) && (msg->fd != 0U) && hyundai_spas_sync_ready() &&
              (msg->data[2] == (uint8_t)(spas->sync_counter + 1U)) &&
              (safety_get_ts_elapsed(safety_ts, spas->sync_requested_at) < HYUNDAI_SPAS_SYNC_INTENT_US);
    if (respond) {
      *response = *msg;
      response->data[2] = (uint8_t)(msg->data[2] + 1U);
      response->data[16] |= spas->tx_direction;
      const uint32_t crc = hyundai_common_canfd_compute_checksum(response);
      response->data[0] = (uint8_t)crc;
      response->data[1] = (uint8_t)(crc >> 8);
    }
  }
  return respond;
}

static bool hyundai_spas_tx(const CANPacket_t *msg) {
  bool allowed = false;
  if (safety_setup.hyundai_canfd_spas_sync) {
    HyundaiSpasState *spas = &safety.hyundai_spas;
    allowed = safety.checking_rx_response && msg_matches(msg, 0x16AU, 0U, 32U) && hyundai_spas_sync_ready() &&
              (spas->rx_at[1] == safety_ts) && (msg->data[2] == (uint8_t)(spas->rx_counter[1] + 1U)) &&
              ((spas->tx_direction == 0x60U) || (spas->tx_direction == 0x80U)) &&
              ((msg->data[16] & 0xE0U) == spas->tx_direction) && hyundai_spas_checksum_valid(msg) &&
              (safety_get_ts_elapsed(safety_ts, spas->started_at) < HYUNDAI_SPAS_LEASE_US) &&
              (!spas->tx_seen[1] || (safety_get_ts_elapsed(safety_ts, spas->tx_at[1]) >= 15000U));
    if (allowed) {
      spas->tx_at[1] = safety_ts;
      spas->tx_seen[1] = true;
    }
  } else if (safety_setup.hyundai_canfd_spas && (msg->bus == hyundai_spas_bus()) && !safety.relay_malfunction) {
    if (hyundai_spas_takeover_pending() && !hyundai_spas_can_tx()) {
      safety.hyundai_spas.phase = HYUNDAI_SPAS_RESTORE;
    }
    if ((msg->addr == 0x7B1U) && (GET_LEN(msg) == 8U)) {
      allowed = hyundai_spas_tx_diagnostic(msg);
    } else if (((msg->addr == 0x165U) && (GET_LEN(msg) == 24U)) || ((msg->addr == 0x16AU) && (GET_LEN(msg) == 32U))) {
      allowed = hyundai_spas_tx_indicator(msg);
    } else {
    }
  }
  return allowed;
}

#endif  // SAFETY_MODES_HYUNDAI_SPAS_H

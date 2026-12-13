#!/usr/bin/env bash
# =============================================================================
# DRISHTI - Network Impairment Testing Script
#
# Tests the perception system under bandwidth-limited network conditions
# using Linux tc (traffic control) for traffic shaping.
#
# Tests:
#   - Normal network (baseline)
#   - Bandwidth limited to competition cap
#   - Bandwidth below cap
#   - High latency
#   - Packet loss
#   - Burst packet loss
#   - Temporary connection loss
#
# Usage:
#   ./scripts/network_imairment_test.sh [apply|clear|status] [interface]
#
# WARNING: This modifies network configuration. Use with care.
# =============================================================================

set -euo pipefail

INTERFACE="${1:-wlan0}"
ACTION="${2:-status}"

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

log_info()  { echo -e "${GREEN}[INFO]${NC}  $*"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC}  $*"; }
log_error() { echo -e "${RED}[ERROR]${NC} $*"; }

# Check if running as root
if [[ $EUID -ne 0 ]]; then
    log_error "This script requires root privileges (tc modifies network config)"
    log_info "Run with sudo: sudo $0 $*"
    exit 1
fi

# Check if tc is available
if ! command -v tc &> /dev/null; then
    log_error "tc (traffic control) is not installed. Install with: sudo apt install iproute2"
    exit 1
fi

# Check if interface exists
if ! ip link show "$INTERFACE" &>/dev/null; then
    log_error "Interface $INTERFACE not found. Available interfaces:"
    ip link show | grep -E '^[0-9]+:' | awk -F': ' '{print $2}'
    exit 1
fi

clear_tc() {
    log_info "Clearing tc rules on $INTERFACE..."
    tc qdisc del dev "$INTERFACE" root 2>/dev/null || true
    tc qdisc del dev "$INTERFACE" ingress 2>/dev/null || true
    log_info "TC rules cleared"
}

apply_normal() {
    log_info "Applying normal network conditions (no impairment)..."
    clear_tc
    log_info "Normal network restored"
}

apply_bandwidth_cap() {
    local cap_bps="${1:-1000000}"  # Default 1 Mbps
    local burst_bps="${2:-200000}"  # Default 200 kbps burst

    log_info "Applying bandwidth cap: $cap_bps bps (burst: $burst_bps bps) on $INTERFACE..."

    clear_tc

    # Create root qdisc with HTB for bandwidth shaping
    tc qdisc add dev "$INTERFACE" root handle 1: htb default 10

    # Root class with total bandwidth limit
    tc class add dev "$INTERFACE" parent 1: classid 1:1 htb rate "${cap_bps}bps" burst "${burst_bps}bps"

    # Default class for all traffic
    tc class add dev "$INTERFACE" parent 1:1 classid 1:10 htb rate "${cap_bps}bps" burst "${burst_bps}bps" prio 1

    # Attach sfq for fair queuing within the class
    tc qdisc add dev "$INTERFACE" parent 1:10 handle 10: sfq perturb 10

    log_info "Bandwidth cap applied: $cap_bps bps"
}

apply_latency() {
    local delay="${1:-100ms}"  # Default 100ms RTT (50ms each way)
    local jitter="${2:-20ms}"

    log_info "Applying latency: $delay (jitter: $jitter) on $INTERFACE..."

    clear_tc

    tc qdisc add dev "$INTERFACE" root netem delay "$delay" "$jitter"

    log_info "Latency applied: $delay ± $jitter"
}

apply_packet_loss() {
    local loss="${1:-5%}"  # Default 5% packet loss

    log_info "Applying packet loss: $loss on $INTERFACE..."

    clear_tc

    tc qdisc add dev "$INTERFACE" root netem loss "$loss"

    log_info "Packet loss applied: $loss"
}

apply_burst_loss() {
    local loss="${1:-20%}"  # Default 20% burst loss
    local burst="${2:-5}"   # Default 5 packets in burst

    log_info "Applying burst packet loss: $loss (burst: $burst packets) on $INTERFACE..."

    clear_tc

    tc qdisc add dev "$INTERFACE" root netem loss "$loss" "$burst%"

    log_info "Burst packet loss applied: $loss (burst: $burst)"
}

apply_connection_loss() {
    log_info "Simulating connection loss (interface down)..."
    ip link set "$INTERFACE" down
    log_info "Interface $INTERFACE is DOWN. Bring back with: ip link set $INTERFACE up"
}

restore_connection() {
    log_info "Restoring interface $INTERFACE..."
    ip link set "$INTERFACE" up
    sleep 2
    log_info "Interface $INTERFACE is UP"
}

show_status() {
    log_info "Current TC configuration on $INTERFACE:"
    tc qdisc show dev "$INTERFACE" 2>/dev/null || echo "  No qdisc configured"
    echo ""
    tc class show dev "$INTERFACE" 2>/dev/null || echo "  No classes configured"
    echo ""
    tc filter show dev "$INTERFACE" 2>/dev/null || echo "  No filters configured"
}

# Main logic
case "$ACTION" in
    apply)
        # Apply specific impairment based on additional args
        case "${3:-normal}" in
            normal)
                apply_normal
                ;;
            bandwidth)
                apply_bandwidth_cap "${4:-1000000}" "${5:-200000}"
                ;;
            latency)
                apply_latency "${4:-100ms}" "${5:-20ms}"
                ;;
            loss)
                apply_packet_loss "${4:-5%}"
                ;;
            burst)
                apply_burst_loss "${4:-20%}" "${5:-5}"
                ;;
            down)
                apply_connection_loss
                ;;
            up)
                restore_connection
                ;;
            *)
                log_error "Unknown impairment: $3"
                log_info "Available: normal, bandwidth, latency, loss, burst, down, up"
                exit 1
                ;;
        esac
        ;;
    clear)
        clear_tc
        ;;
    status)
        show_status
        ;;
    *)
        echo "Usage: $0 {apply|clear|status} [interface] [impairment] [param1] [param2]"
        echo ""
        echo "  apply normal       - Remove all impairments"
        echo "  apply bandwidth    - Limit bandwidth (bps, burst_bps)"
        echo "  apply latency      - Add delay (delay, jitter)"
        echo "  apply loss         - Add packet loss (%)"
        echo "  apply burst        - Add burst packet loss (loss%, burst_count)"
        echo "  apply down         - Bring interface down"
        echo "  apply up           - Bring interface up"
        echo "  clear              - Clear all tc rules"
        echo "  status             - Show current tc configuration"
        echo ""
        echo "Example:"
        echo "  sudo $0 apply bandwidth wlan0 1000000 200000"
        echo "  sudo $0 apply latency wlan0 100ms 20ms"
        echo "  sudo $0 apply loss wlanot 5%"
        exit 1
        ;;
esac
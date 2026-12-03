#!/bin/bash
# run_bw.sh BW : switch ESP bandwidth, time until all 4 stations are back (T5), then T2 x3 and T3/T4 x3
BW=$1; L=/tmp/claude-1000/-home-mugesram/ba08ea85-0f14-40bd-a236-919d411b4977/scratchpad; P=~/lora_esp32_rx/.venv/bin/python
PIS="drone1:192.168.4.6 drone2:192.168.4.8 drone3:192.168.4.4"
t0=$(date +%s.%N); $P esp.py 1.5 bw $BW | grep -E "bw set|switched"
while :; do n=$($P esp.py 1.2 status | grep -o "sta=[0-9]*" | tail -1); [ "$n" = "sta=4" ] && break; [ $(echo "$(date +%s) - ${t0%.*} > 300" | bc) = 1 ] && { echo "T5: not all back after 300 s ($n)"; break; }; sleep 1; done
echo "T5 switch to $BW: all 4 back after $(echo "$(date +%s.%N) - $t0" | bc | cut -c1-5) s"
sleep 5
($P esp.py 260 > $L/esp_bw$BW.log &)
for i in 1 2 3; do echo "T2 run $i (drone1 only, $BW MHz):"; python3 relay.py 30 drone1:192.168.4.6; sleep 5; done
for i in 1 2 3; do echo "T3/T4 run $i (3 Pis at once, $BW MHz):"; python3 relay.py 30 $PIS; sleep 5; done
sleep 3; echo "ESP during $BW MHz: worst min-heap $(grep -o 'min=[0-9]*' $L/esp_bw$BW.log | tail -1), busiest cores: $(grep -o 'cpu0=[0-9]* cpu1=[0-9]*' $L/esp_bw$BW.log | sort -t= -k2 -n | tail -1), station leaves during runs: $(grep -c 'E leave' $L/esp_bw$BW.log)"

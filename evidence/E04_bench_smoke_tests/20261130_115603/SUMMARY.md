# REII Increment 4 smoke test - run 20261130_115603

* Ground station: `COM9`  |  Crane: `None`
* Link: ch 77 (2477 MHz), 2 Mbps, CRC-16, 5-byte addresses, ARC 5 / ARD 500 us (ICD v1 IF10.0)
* Pass criteria: PER < 5.0 % and max RTT < 4.15 ms

## Gates

### G2 Ground station radio (NodeMCU-32S): **PASS**

         no READY after reset - asking with a bare Enter
    OK   radio.begin() OK
         GS,LINK,mode=APP,ch=77,rate=2M,pa=LOW,arc=5,ard_us=500,profile=ICD,payload=dyn32+ackpl32,tx_to=REII2,radio=OK

### G3 Both ends set to profile ICD, APP mode, PA MIN: **PASS**

         crane console not available - crane must already be in the same profile (its boot default is ICD)
    OK   GS mode=APP,ch=77,rate=2M,pa=MIN,arc=5,ard_us=500,profile=ICD,payload=dyn32+ackpl32,tx_to=REII2,radio=OK

### G4 Smoke ICD PA MIN: **PASS**

         PER 3.5 % (limit 5.0), RTT max 3.97 ms (limit 4.15), crane received None, ACK lost None, never arrived None
         193/193 ACKs carried a valid 0x81 telemetry frame; 191 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

### G3 Both ends set to profile ICD, APP mode, PA LOW: **PASS**

         crane console not available - crane must already be in the same profile (its boot default is ICD)

### G4 Smoke ICD PA LOW: **PASS**

         PER 0.0 % (limit 5.0), RTT max 1.586 ms (limit 4.15), crane received None, ACK lost None, never arrived None
         200/200 ACKs carried a valid 0x81 telemetry frame; 199 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

### G3 Both ends set to profile ICD, APP mode, PA HIGH: **PASS**

         crane console not available - crane must already be in the same profile (its boot default is ICD)
    OK   GS mode=APP,ch=77,rate=2M,pa=HIGH,arc=5,ard_us=500,profile=ICD,payload=dyn32+ackpl32,tx_to=REII2,radio=OK

### G4 Smoke ICD PA HIGH: **PASS**

         PER 0.5 % (limit 5.0), RTT max 2.388 ms (limit 4.15), crane received None, ACK lost None, never arrived None
         198/199 ACKs carried a valid 0x81 telemetry frame; 197 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

### G3 Both ends set to profile ICD, APP mode, PA MAX: **PASS**

         crane console not available - crane must already be in the same profile (its boot default is ICD)
    OK   GS mode=APP,ch=77,rate=2M,pa=MAX,arc=5,ard_us=500,profile=ICD,payload=dyn32+ackpl32,tx_to=REII2,radio=OK

### G4 Smoke ICD PA MAX: **PASS**

         PER 0.0 % (limit 5.0), RTT max 1.588 ms (limit 4.15), crane received None, ACK lost None, never arrived None
         200/200 ACKs carried a valid 0x81 telemetry frame; 199 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

## Smoke runs

| profile | PA | n | ACKed | PER % | crane rx | ACK lost | never arrived | RTT avg / max ms | retries (max) | telemetry | result |
|---|---|---|---|---|---|---|---|---|---|---|---|
| ICD | MIN | 200 | 193 | 3.5 |  |  |  | 0.88 / 3.97 | 56 (5) | 193 | **PASS** |
| ICD | LOW | 200 | 200 | 0.0 |  |  |  | 0.805 / 1.586 | 3 (1) | 200 | **PASS** |
| ICD | HIGH | 200 | 199 | 0.5 |  |  |  | 0.812 / 2.388 | 10 (5) | 198 | **PASS** |
| ICD | MAX | 200 | 200 | 0.0 |  |  |  | 0.81 / 1.588 | 4 (1) | 200 | **PASS** |

* ICD PA MIN: 193/193 ACKs carried a valid 0x81 telemetry frame; 191 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)
* ICD PA LOW: 200/200 ACKs carried a valid 0x81 telemetry frame; 199 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)
* ICD PA HIGH: 198/199 ACKs carried a valid 0x81 telemetry frame; 197 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)
* ICD PA MAX: 200/200 ACKs carried a valid 0x81 telemetry frame; 199 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

## Files

* `smoke.csv` - one row per round (rig_rx = the crane logged that seq, so 'never arrived' and 'arrived but ACK lost' are separated)
* `sweep.csv` - one row per profile / PA run
* `groundstation.log`, `rig.log` - raw captures

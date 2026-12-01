# REII Increment 4 smoke test - run 20261130_115434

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

### G4 Smoke ICD PA MIN: **FAIL**

         PER 8.5 % (limit 5.0), RTT max 4.776 ms (limit 4.15), crane received None, ACK lost None, never arrived None
         149/183 ACKs carried a valid 0x81 telemetry frame; 116 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

### G3 Both ends set to profile ICD, APP mode, PA LOW: **PASS**

         crane console not available - crane must already be in the same profile (its boot default is ICD)
    OK   GS mode=APP,ch=77,rate=2M,pa=LOW,arc=5,ard_us=500,profile=ICD,payload=dyn32+ackpl32,tx_to=REII2,radio=OK

### G4 Smoke ICD PA LOW: **PASS**

         PER 1.0 % (limit 5.0), RTT max 3.971 ms (limit 4.15), crane received None, ACK lost None, never arrived None
         172/198 ACKs carried a valid 0x81 telemetry frame; 147 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

### G3 Both ends set to profile ICD, APP mode, PA HIGH: **PASS**

         crane console not available - crane must already be in the same profile (its boot default is ICD)
    OK   GS mode=APP,ch=77,rate=2M,pa=HIGH,arc=5,ard_us=500,profile=ICD,payload=dyn32+ackpl32,tx_to=REII2,radio=OK

### G4 Smoke ICD PA HIGH: **FAIL**

         PER 11.5 % (limit 5.0), RTT max 4.767 ms (limit 4.15), crane received None, ACK lost None, never arrived None
         118/177 ACKs carried a valid 0x81 telemetry frame; 76 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

### G3 Both ends set to profile ICD, APP mode, PA MAX: **PASS**

         crane console not available - crane must already be in the same profile (its boot default is ICD)
    OK   GS mode=APP,ch=77,rate=2M,pa=MAX,arc=5,ard_us=500,profile=ICD,payload=dyn32+ackpl32,tx_to=REII2,radio=OK

### G4 Smoke ICD PA MAX: **FAIL**

         PER 2.5 % (limit 5.0), RTT max 4.776 ms (limit 4.15), crane received None, ACK lost None, never arrived None
         161/195 ACKs carried a valid 0x81 telemetry frame; 135 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

## Smoke runs

| profile | PA | n | ACKed | PER % | crane rx | ACK lost | never arrived | RTT avg / max ms | retries (max) | telemetry | result |
|---|---|---|---|---|---|---|---|---|---|---|---|
| ICD | MIN | 200 | 183 | 8.5 |  |  |  | 1.522 / 4.776 | 258 (5) | 149 | **FAIL** |
| ICD | LOW | 200 | 198 | 1.0 |  |  |  | 1.296 / 3.971 | 139 (5) | 172 | **PASS** |
| ICD | HIGH | 200 | 177 | 11.5 |  |  |  | 1.658 / 4.767 | 317 (5) | 118 | **FAIL** |
| ICD | MAX | 200 | 195 | 2.5 |  |  |  | 1.377 / 4.776 | 174 (5) | 161 | **FAIL** |

* ICD PA MIN: 149/183 ACKs carried a valid 0x81 telemetry frame; 116 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)
* ICD PA LOW: 172/198 ACKs carried a valid 0x81 telemetry frame; 147 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)
* ICD PA HIGH: 118/177 ACKs carried a valid 0x81 telemetry frame; 76 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)
* ICD PA MAX: 161/195 ACKs carried a valid 0x81 telemetry frame; 135 of them echo the previous round's seq (the ACK payload is pre-loaded, so it answers the command before this one)

## Files

* `smoke.csv` - one row per round (rig_rx = the crane logged that seq, so 'never arrived' and 'arrived but ACK lost' are separated)
* `sweep.csv` - one row per profile / PA run
* `groundstation.log`, `rig.log` - raw captures

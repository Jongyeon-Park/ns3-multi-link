# License

This software is licensed under the terms of the GNU General Public License v2.0 only (GPL-2.0-only). See the LICENSE file for more details.

---

# ns-3 MLD implementation with various MLO modes

A research fork of ns-3 focused on IEEE 802.11be multi-link device and operations.
This repository extends some prior Wi-Fi research branches with support for
Multi-Link Operation (MLO) and Enhanced Multi-Link Single/Multi Radio (EMLXR).

This codebase includes:
- Existing PHY/MAC extensions adopted from previous research forks
- Additional debugging and validation utilities
- Various MLD types and operation modes plus several enhancement solutions from related work
- General EMLXR-mode behavior and extension strategies proposed in this work

---

# Legacy extensions

This repository includes several PHY/MAC implementations introduced in
earlier studies and preserved for reproducibility and debugging.

Included components cover:

Main PHY-layer extensions:
- Second-capture effect
- TGax indoor path loss & spatial channel models  
- MMSE-SNR calculation for MIMO spatial streams
- Post-processing SINR calculation with distinction between preamble/instantaneous SINR 
- Noise-floor normalization

MAC-layer extensions:
- 802.11n/ac/ax support
- A-MPDU reliability improvements
- BAR-related helpers

These components were developed with reference to the following studies
and incorporated as the baseline of this repository.

Related publications:

- Lee et al., *Recovering CSI and Data in Dense Network Environments using IEEE 802.11ax Midamble*, IEEE Access, 2023
- Son et al., *REFRAIN: Promoting Valid Transmissions in High-Density Modern Wi-Fi Networks*, ACM MobiHoc, 2020
- Son et al., *Revisiting Wi-Fi Performance under the Impact of Corrupted Channel State Information*, ACM MSWiM, 2020


---

# MLD/MLO extensions

## Multi-link core implementations from prior work

- Multi-link `MacLow`, `DcfManager`, `EdcaTxopN`, `WifiMacQueue`
- Multi-link MAC address (MLD table)
- STR / Non-STR coordination
- IDC interference impact (CCA/Backoff blindness)
- Multi-link DCF/EDCA controllers
- PHY/MAC early termination for Non-STR devices
- Fairness-oriented CW compensation

Related publication:

- Park et al., *Adaptive Multilink Channel Access under Cross-link Interference in Next-generation WLANs*, IEEE IoTJ, 2024.

---

## Implementations for this work: Various MLO modes & EMLXR 

- NSTR behavior distinction - Default-/Synchronous-mode
- NSTR enhancements - Opportunistic TX mode
- NSTR enhancements - End time alignment (ETA)
- NSTR enhancements - CW addtional adjustments
- EMLXR - MSD / MSL timer support
- EMLXR - link-switching state machine
- EMLXR - Proposed extension strategies (RBS & SAT)

Related publication:

- Park et al., *Demystifying Multi-Link Device Behavior and Performance under Network Saturation in Wi-Fi 7*, (Under Review), 2025.

---

# Environment

Validated on:

- Ubuntu 18.04 LTS
- GCC 5.5
- cmake 3.10.2
- Python 2.7.17

# Build

```bash
CXXFLAGS="-Wno-error=aggressive-loop-optimizations" ./waf configure -d optimized
./waf
```

# Run

## STR

```bash
./waf --run "scratch/single-bss --NstaSLD1=2 --NstaSLD2=1 --NstaMLD=2 --nonStr=0"
```

## NSTR

### Default-mode
```bash
./waf --run "scratch/single-bss --NstaSLD1=2 --NstaSLD2=1 --NstaMLD=2"
```
### Synchronous-mode
```bash
./waf --run "scratch/single-bss --NstaSLD1=2 --NstaSLD2=1 --NstaMLD=2 --sync=1"
```
### Opportunistic TX mode
```bash
./waf --run "scratch/single-bss --NstaSLD1=2 --NstaSLD2=1 --NstaMLD=2 --oTx=1"
```

## ETA

```bash
./waf --run "scratch/single-bss --NstaSLD1=2 --NstaSLD2=1 --NstaMLD=2 --ETA=1 --oTx=1"
```

## JIoT (CW reduction)

```bash
./waf --run "scratch/single-bss --NstaSLD1=2 --NstaSLD2=1 --NstaMLD=2 --We=0.7 --AddReward=[0-9]"
```

## EMLXR

```bash
./waf --run "scratch/single-bss --NstaSLD1=2 --NstaSLD2=1 --NstaMLD=2 --emlxr=1 --emlxrDelay=256"
```

## Proposed

```bash
./waf --run "scratch/single-bss --NstaSLD1=2 --NstaSLD2=1 --NstaMLD=2 --emlxr=1 --emlxrDelay=256 --RBS=1 --SAT=1"
```


# Smart Toilet System - Reverse Engineering Project

This repository contains the documentation and revised firmware for a Smart Toilet System, originally based on world-class manufacturing standards (Moen). 

The goal of this project is to redesign and optimize the control system using the ESP32 platform to ensure higher reliability, better remote management, and custom feature integration.

## 🛠 Project Scope
- **Hardware Architecture**: Reverse engineering of original logic boards.
- **Microcontroller**: ESP32-WROOM Series.
- **Control Interface**: PCF8574 I/O Expansion for peripheral management.
- **Power Management**: Optimized N-Channel MOSFET drivers (AO4800) with added flyback protection.
- **Safety Features**: Enhanced hardware debouncing and Power-On Reset (POR) delay circuits.
- **OTA Updates**: Integrated ElegantOTA for seamless wireless firmware management.

## 📄 Documentation
For security and proprietary reasons, the full design source files (KiCad) are not shared. Provided in this repository are:
- **PCB Layout (PDF)**: High-resolution plots for component placement and routing review.
- **Firmware (.ino)**: Optimized control logic (Redacted for sensitive credentials).

## ⚖️ Legal & Confidentiality
This project is the result of intensive reverse engineering and technical redesign. All intellectual property regarding the specific implementation and logic flow remains confidential.

---
**Maintained by:** [Mamang Sukabumi]  
**Status:** Revision Phase #2- GPIO Remapping & Power Stability Improvements

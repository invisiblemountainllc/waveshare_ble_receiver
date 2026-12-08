# Waveshare ESP32-S3 RLCD Firmware Installation (Windows 11)

This guide explains how to flash the pre-compiled firmware onto your **Waveshare ESP32-S3 RLCD** display on Windows 11. No Arduino IDE, source code, or libraries are required. **IMPORTANT:** If you use the pre-compiled binary to install on the Waveshare display, you will want to insert a FAT32 formatted SD card in the display. On first boot, the display will create a settings.txt file on the card. You can then power the display down and and edit the settings.txt file on your PC (with a SD card reader) with your actual user position and other desired settings. Subsequent boots will then read your custom settings off the card. **Note also, that the pre-compiled code will put the display into deep sleep after 5 minutes**. The display is not off, it is sleeping. To wake the display up from a deep sleep, **press the left button on the display, not the normal middle (power button)**. Also, while the display is in deep sleep, **the USB will not connect to a PC while sleeping**, so it is important to know how to wake it up with the left button in that case!

---

## Step 1: Extract the ZIP Folder
1. Right-click the downloaded `.zip` file and select **Extract All...**
2. Extract the contents to a simple folder on your computer (for example, `C:\Firmware\`).
3. Make sure your `.merged.bin` file is inside this extracted folder.

---

## Step 2: Install Arduino CLI
1. Open **Windows Terminal** or **PowerShell** (right-click the Start button and select **Terminal**).
2. Run the following command to install Arduino CLI:
   ```powershell
   winget install ArduinoSA.CLI
   ```
3. **Close and reopen** PowerShell so Windows recognizes the new `arduino-cli` command.
4. *(One-time setup)* Initialize and install the ESP32 core tools so Arduino CLI has the ESP32 flasher:
   ```powershell
   arduino-cli config init
   arduino-cli core update-index
   arduino-cli core install esp32:esp32
   ```

---

## Step 3: Connect the Waveshare Board & Find the COM Port
1. Plug the **Waveshare ESP32-S3 RLCD** into your PC using a data-capable USB-C cable.
2. Right-click the Windows **Start** button and select **Device Manager**.
3. Expand **Ports (COM & LPT)**.
4. Look for **USB Serial Device (COMx)** (for example, `COM11`) and note the COM port number.

> **Troubleshooting Connection:** If the board does not appear or fails to upload later, put it into manual download mode:
> 1. Press and hold the **BOOT** button on the board.
> 2. While holding BOOT, press and release the **RESET** (or RST) button.
> 3. Release the **BOOT** button.

---

## Step 4: Flash the Firmware
1. In PowerShell, navigate to the folder where you extracted the `.zip` file:
   ```powershell
   cd "C:\(\path\to\your\extracted\folder\)"
   ```
2. Run the upload command below—**replace `COM11`** with your actual COM port and **`YourSketch.ino.merged.bin`** with your exact `.bin` filename:
   ```powershell
   arduino-cli upload -p COM11 --fqbn esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc --input-file "YourSketch.ino.merged.bin"
   ```
3. Wait until PowerShell reports `Hash of data verified` and `Hard resetting via RTS pin...`.

---

## Step 5: Restart the Display
1. Press the **RESET** button on the Waveshare board (or unplug the USB-C cable and plug it back in).
2. Your display will now boot with the new firmware.

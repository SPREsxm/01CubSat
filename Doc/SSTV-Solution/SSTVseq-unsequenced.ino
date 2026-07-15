// SSTVseq ordering exercise for esp32_cam_sstv_V2.ino
//
// Instructions:
// 1. Put these blocks back into the correct Robot36 transmit order.
// 2. Replace each "case TODO_*" with the correct SSTVseq value.
// 3. Replace each "SSTVseq = TODO_*" with the correct next state.
// 4. Decide whether each "SSTVseq = TODO_*" means moving to the next block,
//    looping back to a line-start block, or entering the footer block.

// Block A
case TODO_A: {
  if (rasterX == currentSSTV_ptr->width) {
    rasterX = 0;
    rasterY++;

    if (rasterY == currentSSTV_ptr->height) {
      SSTVseq = TODO_A_DONE;
      HEADERptr = 0;
    } else {
      SSTVseq = TODO_A_NEXT_LINE;
    }
  } else {
    uint8_t val = getRobot36Pixel(rasterX, rasterY, true);
    uint32_t f = map(val, 0, 255, 1500, 2300);
    FTW = (uint32_t)(FTOFTW * f);
    SSTVnext += currentSSTV_ptr->c_pixel_time;
    rasterX++;
  }
} break;

// Block B
case TODO_B:
  FTW = FT_1900;
  SSTVnext += currentSSTV_ptr->c_porch_time;
  rasterX = 0;
  SSTVseq = TODO_B_NEXT;
  break;

// Block C
case TODO_C:
  FTW = FT_1200;
  SSTVnext += 30.0;
  SSTVseq = TODO_C_NEXT;
  rasterX = 0;
  rasterY = 0;
  break;

// Block D
case TODO_D:
  FTW = ((rasterY & 1) == 0) ? FT_1500 : FT_2300;
  SSTVnext += currentSSTV_ptr->c_gap_time;
  SSTVseq = TODO_D_NEXT;
  break;

// Block E
case TODO_E:
  if (SSTV_HEADER[HEADERptr + 1] == 0) {
    SSTVseq = TODO_E_DONE;
    HEADERptr = 0;
  } else {
    FTW = SSTV_HEADER[HEADERptr++];
    SSTVnext += (float)SSTV_HEADER[HEADERptr++];
  }
  break;

// Block F
case TODO_F:
  FTW = FT_1200;
  SSTVnext += currentSSTV_ptr->sync_time;
  SSTVseq = TODO_F_NEXT;
  break;

// Block G
case TODO_G:
  if (SSTV_FOOTER[HEADERptr + 1] == 0) {
    SSTV_RUNNING = false;
    SSTVseq = TODO_G_RESET;
    FTW = 0;
    PCW = 0;
    ledcWrite(AUDIO_OUT_PIN, 0);
  } else {
    FTW = SSTV_FOOTER[HEADERptr++];
    SSTVnext += (float)SSTV_FOOTER[HEADERptr++];
  }
  break;

// Block H
case TODO_H:
  SSTVtime = 0;
  HEADERptr = 0;
  VISparity = 0;
  VISsr = currentSSTV_ptr->vis_code;
  FTW = SSTV_HEADER[HEADERptr++];
  SSTVnext = (float)SSTV_HEADER[HEADERptr++];
  SSTVseq = TODO_H_NEXT;
  break;

// Block I
case TODO_I:
  FTW = FT_1500;
  SSTVnext += currentSSTV_ptr->sync_porch_time;
  rasterX = 0;
  SSTVseq = TODO_I_NEXT;
  break;

// Block J
case TODO_J:
  if (rasterX == currentSSTV_ptr->width) {
    rasterX = 0;
    SSTVseq = TODO_J_DONE;
  } else {
    uint8_t val = getRobot36Pixel(rasterX, rasterY, false);
    uint32_t f = map(val, 0, 255, 1500, 2300);
    FTW = (uint32_t)(FTOFTW * f);
    SSTVnext += currentSSTV_ptr->y_pixel_time;
    rasterX++;
  }
  break;

// Block K
case TODO_K: {
  if (HEADERptr == 7) {
    HEADERptr = 0;
    FTW = (VISparity) ? FT_1100 : FT_1300;
    SSTVnext += 30.0;
    SSTVseq = TODO_K_DONE;
  } else {
    if (VISsr & 0x01) {
      VISparity ^= 0x01;
      FTW = FT_1100;
    } else {
      FTW = FT_1300;
    }
    VISsr >>= 1;
    SSTVnext += 30.0;
    HEADERptr++;
  }
} break;

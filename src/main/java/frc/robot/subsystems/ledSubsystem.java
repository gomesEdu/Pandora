// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;

public class ledSubsystem extends SubsystemBase {

  public enum LedMode {
    OFF,
    SOLID,
    BREATH,
    RAINBOW,
    CHASE
  }

  private final AddressableLED m_led;
  private final AddressableLEDBuffer m_buffer;

  private LedMode m_mode = LedMode.OFF;

  // parâmetros de efeitos
  private int m_hueOffset = 0;
  private int m_tick = 0;

  // cor HSV para SOLID/BREATH
  private int m_solidH = 120; // verde
  private int m_solidS = 255;
  private int m_solidV = 80;

  public ledSubsystem(int pwmPort, int ledCount) {
    m_led = new AddressableLED(pwmPort);
    m_buffer = new AddressableLEDBuffer(ledCount);

    m_led.setLength(m_buffer.getLength());
    setAllHSV(0, 0, 0); // começa apagado
    m_led.setData(m_buffer);
    m_led.start();
  }

  // ===================== API pública =====================

  public void setMode(LedMode mode) {
    m_mode = mode;
  }

  public void setSolidHSV(int h, int s, int v) {
    m_solidH = clamp(h, 0, 180);
    m_solidS = clamp(s, 0, 255);
    m_solidV = clamp(v, 0, 255);
    m_mode = LedMode.SOLID;
  }

  public LedMode getMode() {
    return m_mode;
  }

  public void off() {
    m_mode = LedMode.OFF;
  }

  // ===================== loop =====================

  @Override
  public void periodic() {
    switch (m_mode) {
      case OFF:
        setAllHSV(0, 0, 0);
        break;

      case SOLID:
        setAllHSV(m_solidH, m_solidS, m_solidV);
        break;

      case BREATH:
        breathHSV(m_solidH, m_solidS, m_solidV);
        break;

      case RAINBOW:
        rainbow();
        break;

      case CHASE:
        chaseHSV(m_solidH, m_solidS, m_solidV);
        break;
    }

    m_led.setData(m_buffer);
    m_tick++;
  }

  // ===================== efeitos =====================

  private void setAllHSV(int h, int s, int v) {
    for (int i = 0; i < m_buffer.getLength(); i++) {
      m_buffer.setHSV(i, h, s, v);
    }
  }

  private void rainbow() {
    for (int i = 0; i < m_buffer.getLength(); i++) {
      int hue = (m_hueOffset + (i * 180 / m_buffer.getLength())) % 180;
      m_buffer.setHSV(i, hue, 255, 128);
    }
    m_hueOffset = (m_hueOffset + 3) % 180; // velocidade do arco-íris
  }

  private void chaseHSV(int h, int s, int v) {
    int len = m_buffer.getLength();
    int head = (m_tick / 2) % len; // velocidade do chase
    for (int i = 0; i < len; i++) {
      int dist = (i - head + len) % len;
      int vv = (dist == 0) ? v : (dist == 1 ? v / 3 : 0);
      m_buffer.setHSV(i, h, s, vv);
    }
  }

  private void breathHSV(int h, int s, int vMax) {
    // seno discreto simples (0..1..0) usando triangular para ser leve
    int period = 80; // ticks (20ms cada) => ~1.6s
    int t = m_tick % period;
    int tri = (t < period / 2) ? t : (period - 1 - t);
    double scale = tri / (double) (period / 2 - 1);
    int v = (int) Math.round(vMax * scale);
    setAllHSV(h, s, v);
  }

  private void snakeEffect(){
    //hihihi
  }

  // ===================== util =====================

  private static int clamp(int x, int lo, int hi) {
    return Math.max(lo, Math.min(hi, x));
  }
}
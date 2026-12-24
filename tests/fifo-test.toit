// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by an MIT-style license that can be
// found in the package's LICENSE file.

/**
Tests reading of the FIFO with a simulated sensor.
Runs on the host.
*/

import expect show *
import serial

import ..src.lis3dh

class FakeRegisters extends serial.Registers:
  static WHO-AM-I_ ::= 0x0f
  static CTRL-REG5_ ::= 0x24
  static FIFO-SRC-REG_ ::= 0x2f

  fifo-size/int := 0

  read-bytes register/int count/int -> ByteArray:
    if register == WHO-AM-I_: return #[0x33]
    if register == CTRL-REG5_: return #[0b0100_0000]
    if register == FIFO-SRC-REG_:
      // A new sample arrives before each read, until the FIFO is full.
      if fifo-size < 32: fifo-size++
      return #[fifo-size == 32 ? 0b1101_1111 : fifo-size]
    return ByteArray count

  read-bytes register/int count/int [failure] -> ByteArray:
    return read-bytes register count

  write-bytes register/int data/ByteArray -> none:

class FakeDevice implements serial.Device:
  registers/FakeRegisters ::= FakeRegisters
  read amount/int -> ByteArray: unreachable
  write bytes/ByteArray -> none: unreachable

main:
  [1, 31, 32].do: | count/int |
    sensor := Lis3dh FakeDevice
    with-timeout --ms=2_000:
      expect-equals count (sensor.read-all --min-samples=count).size

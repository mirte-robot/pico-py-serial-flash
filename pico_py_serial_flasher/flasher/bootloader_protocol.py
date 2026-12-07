import time
import serial
import binascii
from .util import debug, puts, exit_prog, hex_bytes_to_int, bytes_to_little_end_uint32, little_end_uint32_to_bytes
from dataclasses import dataclass


@dataclass
class PicoInfo:
    flash_addr: int
    flash_size: int
    erase_size: int
    write_size: int
    max_data_len: int


@dataclass
class Protocol_RP2040:
    # The bootloader reads opcodes of 4 bytes. If it got some extra bytes
    # earlier (e.g. a failed flash, or a command meant for the application),
    # it is out of step: then a padding byte is sent before each next sync
    # attempt, until it answers again.
    MAX_SYNC_ATTEMPTS: int = 8
    has_sync: bool = False
    wait_time_before_read = 0.03  # seconds
    # How long to wait for a full answer. Some commands take a while, e.g. SEAL
    # calculates a CRC over the whole image.
    sync_timeout = 0.3  # seconds
    response_timeout = 5.0  # seconds

    Opcodes = {
        'Sync': bytes('SYNC', 'utf-8'),
        'Read': bytes('READ', 'utf-8'),
        'Csum': bytes('CSUM', 'utf-8'),
        'CRC': bytes('CRCC', 'utf-8'),
        'Erase': bytes('ERAS', 'utf-8'),
        'Write': bytes('WRIT', 'utf-8'),
        'Seal': bytes('SEAL', 'utf-8'),
        'Go': bytes('GOGO', 'utf-8'),
        'Info': bytes('INFO', 'utf-8'),
        'ResponseSync': bytes('PICO', 'utf-8'),
        'ResponseSyncWota': bytes('WOTA', 'utf-8'),
        'ResponseOK': bytes('OKOK', 'utf-8'),
        'ResponseErr': bytes('ERR!', 'utf-8')
    }

    @staticmethod
    def read_until(conn: serial.Serial, length: int, timeout: float, done=None) -> bytes:
        # Read until length bytes arrived, done(data) is true, or the timeout
        # passed. The port does not wait by itself (timeout=0).
        data = bytes()
        end = time.monotonic() + timeout
        while len(data) < length and time.monotonic() < end:
            data += conn.read(length - len(data))
            if done is not None and done(data):
                break
            if len(data) < length:
                time.sleep(0.001)
        return data

    def read_bootloader_resp(self, conn: serial.Serial, response_len: int, exit_before_flash=True) -> (bytes, bytes):
        # Wait for the full answer: how long it takes depends on the command.
        debug("Start reading until the response length is hit. Resp_len: " + str(response_len))
        err = self.Opcodes["ResponseErr"]
        all_bytes = self.read_until(conn, response_len, self.response_timeout,
                                    lambda data: data.startswith(err))
        data_bytes = bytes()
        if all_bytes.startswith(err):
            puts("The Pico answered with an error (" + str(all_bytes) + "). Please try again.")
            exit_prog(exit_before_flash)
        elif len(all_bytes) < response_len:
            puts("No complete answer from the Pico within " + str(self.response_timeout) + " s (got "
                 + str(all_bytes) + "). Please try again.")
            exit_prog(exit_before_flash)
        else:
            data_bytes = all_bytes.removeprefix((self.Opcodes["ResponseOK"][:]))
            debug("No error encoutered")

        debug("Complete Buff: " + str(all_bytes))
        debug("Data buff: " + str(data_bytes))
        debug("Len Data buff: " + str(len(data_bytes)))
        return all_bytes, data_bytes

    def sync_cmd(self, conn: serial.Serial) -> bool:
        sync_response = self.Opcodes["ResponseSync"]
        try:
            debug("Serial conn port used: " + str(conn.port))
            # Forget old answers, e.g. of an earlier flash that stopped.
            conn.reset_input_buffer()
            for attempt in range(self.MAX_SYNC_ATTEMPTS):
                if attempt > 0:
                    # Out of step: shift by one byte, then try again.
                    conn.write(bytes(1))
                debug("Starting sync command by sending: " + str(self.Opcodes["Sync"][:]))
                conn.write(self.Opcodes["Sync"][:])
                response = self.read_until(conn, 64, self.sync_timeout,
                                           lambda data: data.endswith(sync_response))
                debug("Response to sync: " + str(response))
                if response.endswith(sync_response):
                    if attempt > 0:
                        puts("The bootloader was out of step, synced again after " + str(attempt) + " padding bytes.")
                    puts("Found a Pico device who responded to sync.")
                    self.has_sync = True
                    return self.has_sync
            puts("No Pico bootloader found that will respond to the sync command. Is your device connected "
                 "and in bootloader?")
            exit_prog(True)
        except serial.SerialTimeoutException:
            puts("Serial timeout expired.")
            exit_prog(True)

    def info_cmd(self, conn: serial.Serial) -> PicoInfo:
        expected_len = len(self.Opcodes['ResponseOK']) + (4 * 5)
        conn.write(self.Opcodes["Info"][:])
        debug("Written following bytes to Pico: " + str(self.Opcodes["Info"][:]))
        _, resp_ok_bytes = self.read_bootloader_resp(conn, expected_len, True)
        decoded_arr = []
        if len(resp_ok_bytes) <= 0:
            puts("Something went horribly wrong. Please POR and retry.")
            exit_prog(True)
        else:
            decoded_arr = hex_bytes_to_int(resp_ok_bytes)
            debug("Decoded data array: " + str(decoded_arr))

        flash_addr = bytes_to_little_end_uint32(resp_ok_bytes)
        flash_size = bytes_to_little_end_uint32(resp_ok_bytes[4:])
        erase_size = bytes_to_little_end_uint32(resp_ok_bytes[8:])
        write_size = bytes_to_little_end_uint32(resp_ok_bytes[12:])
        max_data_len = bytes_to_little_end_uint32(resp_ok_bytes[16:])
        this_pico_info = PicoInfo(flash_addr, flash_size, erase_size, write_size, max_data_len)

        debug("flash_addr: " + str(flash_addr))
        debug("flash_size: " + str(flash_size))
        debug("erase_size: " + str(erase_size))
        debug("write_size: " + str(write_size))
        debug("max_data_len: " + str(max_data_len))

        return this_pico_info

    def erase_cmd(self, conn: serial.Serial, addr, length) -> bool:
        expected_bit_n = 3 * 4
        write_buff = bytes()
        write_buff += self.Opcodes['Erase'][:]
        write_buff += little_end_uint32_to_bytes(addr)
        write_buff += little_end_uint32_to_bytes(length)
        if len(write_buff) != expected_bit_n:
            missing_bits = expected_bit_n - len(write_buff)
            b = bytes(missing_bits)
            write_buff += b
        # write_readable = hex_bytes_to_int(write_buff)
        n = conn.write(write_buff)
        debug("Number of bytes written: " + str(n))
        time.sleep(self.wait_time_before_read)
        all_bytes, resp_ok_bytes = self.read_bootloader_resp(conn, len(self.Opcodes['ResponseOK']), True)
        debug("Erased a length of bytes, response is: " + str(all_bytes))
        if all_bytes != self.Opcodes['ResponseOK']:
            return False
        return True

    def write_cmd(self, conn: serial.Serial, addr, length, data):
        expected_bit_n_no_data = len(self.Opcodes['Write']) + 4 + 4
        # expected_bit_n = expected_bit_n_no_data + len(data)
        write_buff = bytes()
        write_buff += self.Opcodes['Write'][:]
        write_buff += little_end_uint32_to_bytes(addr)
        write_buff += little_end_uint32_to_bytes(length)
        len_before_data = len(write_buff)
        if len_before_data != expected_bit_n_no_data:
            missing_bits = expected_bit_n_no_data - len_before_data
            b = bytes(missing_bits)
            write_buff += b
        write_buff += data
        n = conn.write(write_buff)
        debug("Number of bytes written: " + str(n))
        time.sleep(self.wait_time_before_read)
        all_bytes, data_bytes = self.read_bootloader_resp(conn, len(self.Opcodes['ResponseOK']) + 4, True)
        debug("All bytes return from read: " + str(all_bytes))
        # all_bytes_readable = hex_bytes_to_int(all_bytes)
        resp_crc = bytes_to_little_end_uint32(data_bytes)
        calc_crc = binascii.crc32(data)

        if resp_crc != calc_crc:
            return False
        return True

    def seal_cmd(self, conn: serial.Serial, addr, data):
        expected_bits_before_crc = len(self.Opcodes['Seal']) + 4 + 4
        data_length = len(data)
        crc = binascii.crc32(data)
        write_buff = bytes()
        write_buff += self.Opcodes['Seal'][:]
        write_buff += little_end_uint32_to_bytes(addr)
        write_buff += little_end_uint32_to_bytes(data_length)
        len_before_data = len(write_buff)
        if len_before_data != expected_bits_before_crc:
            missing_bits = expected_bits_before_crc - len_before_data
            b = bytes(missing_bits)
            write_buff += b
        write_buff += little_end_uint32_to_bytes(crc)
        wr_buff_read = hex_bytes_to_int(write_buff)
        n = conn.write(write_buff)
        debug("Number of bytes written: " + str(n))
        time.sleep(self.wait_time_before_read)
        all_bytes, data_bytes = self.read_bootloader_resp(conn, len(self.Opcodes['ResponseOK']), False)
        debug("All bytes seal: " + str(all_bytes))
        if all_bytes[:4] != self.Opcodes['ResponseOK']:
            return False
        return True

    def go_to_application_cmd(self, conn: serial.Serial, addr):
        expected_bit_n = len(self.Opcodes['Go']) + 4
        write_buff = bytes()
        write_buff += self.Opcodes['Go'][:]
        write_buff += little_end_uint32_to_bytes(addr)
        if len(write_buff) != expected_bit_n:
            missing_bits = expected_bit_n - len(write_buff)
            b = bytes(missing_bits)
            write_buff += b
        write_readable = hex_bytes_to_int(write_buff)
        n = conn.write(write_buff)

        # Hopaatskeeeeee

        debug("Go.")

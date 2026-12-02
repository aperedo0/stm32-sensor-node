
def test_unknown_command_is_rejected(board):

    response = board.send_command("dance")
    
    assert response == ["Unknown command"]

def test_led_on_and_off_update_status(board):
    assert board.send_command("led_on") == ["OK"]
    assert board.send_command("status")[0].startswith("LED brightness 100%")
    assert board.send_command("led_off") == ["OK"]
    assert board.send_command("status")[0].startswith("LED brightness 0%")
    
def test_sensor_id_is_bme280(board):
    chip_id_response = board.send_command("sensor_id")
    assert chip_id_response == ["BME280 ID 0x60"]

def parse_reading(line):
    output = line.rsplit(" ", 2)
    return (output[0], float(output[1]), output[2])
    
def test_read_returns_realistic_values(board):
    reply_lines = board.send_command("read")
    
    readings = []
    for line in reply_lines:
        parsed_reading = parse_reading(line)
        readings.append(parsed_reading)
        
    assert len(readings) == 4
    
    values_by_unit = {}
    for reading in readings:
        value = reading[1]
        unit = reading[2]

        values_by_unit[unit] = value
    
    assert 10.0 <= values_by_unit["C"] <= 40.0
    assert 0.0 <= values_by_unit["%"] <= 100.0
    assert 900.0 <= values_by_unit["hPa"] <= 1100.0
    
def test_fahrenheit_matches_celsius(board):
    temperature_lines = board.send_command("temp")
    celsius = parse_reading(temperature_lines[0])[1]
    fahrenheit = parse_reading(temperature_lines[1])[1]
    expected_fahrenheit = ((celsius * 9)/5) + 32
    assert abs(fahrenheit - expected_fahrenheit) < 0.02

def test_supply_voltage_is_near_3v3(board):
    supply_line = board.send_command("supply_voltage")[0]
    voltage = supply_line.split()[1]
    voltage = int(voltage)
    assert 3100 <= voltage <= 3500

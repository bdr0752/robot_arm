$ErrorActionPreference = 'Stop'
Push-Location "$PSScriptRoot/.."
try {
    $bsp = 'boards/stm32h723vgtx/bsp'
    $flags = '-Wall', '-Ilib', '-Ilib/motor', '-Ilib/pid', '-Ilib/robot', '-Iapp/robot_arm', '-Itests/stubs/bsp'
    $cases = [ordered]@{
        ft_servo_protocol = 'lib/motor/ft_servo_protocol.c'
        ft_servo_single_turn = 'lib/motor/ft_servo_protocol.c'
        ft_servo_motion = 'lib/motor/ft_Servo.c'
        pid = 'lib/pid/PID.c'
        servo_speed_loop = 'lib/pid/PID.c', 'lib/robot/servo_speed_loop.c'
        servo_angle_loop = 'lib/pid/PID.c', 'lib/robot/servo_speed_loop.c', 'lib/robot/servo_angle_loop.c'
        ft_servo_bus = 'lib/motor/ft_servo_bus.cpp', "$bsp/uart.cpp", "$bsp/rs485.cpp"
        vofa = 'app/robot_arm/vofa.cpp', "$bsp/uart.cpp", "$bsp/irq_lock.cpp"
    }
    New-Item -ItemType Directory -Force build/host | Out-Null
    foreach ($name in $cases.Keys) {
        $out = "build/host/test_$name.exe"
        $sources = $cases[$name]
        if (Test-Path "tests/test_$name.cpp") {
            g++ -std=c++11 @flags "tests/test_$name.cpp" $sources -o $out
        } else {
            gcc -std=c11 @flags -flto -O1 "tests/test_$name.c" $sources -o $out -lm
        }
        if ($LASTEXITCODE) { throw "编译失败 $name" }
        & $out
        if ($LASTEXITCODE) { throw "测试失败 $name" }
        Write-Output "PASS $name"
    }
} finally {
    Pop-Location
}

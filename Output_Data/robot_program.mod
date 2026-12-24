MODULE c3_robot_program
  ! C3 Digital Twin Workshop - Box Machining
  ! P3/R3 robot_path final path export (Dijkstra + string pulling)
  ! generated_at_utc: 2026-12-24T05:53:48Z
  ! Coordinate unit: mm; waypoints are 2D floor coordinates with z = 0

  PERS tooldata tool_c3 := [TRUE,[[0,0,0],[1,0,0,0]],[1,[0,0,0],[1,0,0,0],0,0,0]];
  PERS wobjdata wobj_c3 := [FALSE,TRUE,"",[[0,0,0],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];

  ! T01 raw_to_cnc_01 source=RAW_BUFFER target=CNC_01
  CONST robtarget pT01_00 := [[1200.000,1200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT01_01 := [[1200.000,1360.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT01_02 := [[1925.000,3825.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT01_03 := [[2300.000,4040.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT01_04 := [[2300.000,4200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T02 raw_to_cnc_02 source=RAW_BUFFER target=CNC_02
  CONST robtarget pT02_00 := [[1200.000,1200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT02_01 := [[1200.000,1360.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT02_02 := [[1925.000,3825.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT02_03 := [[3700.000,4040.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT02_04 := [[3700.000,4200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T03 raw_to_cnc_03 source=RAW_BUFFER target=CNC_03
  CONST robtarget pT03_00 := [[1200.000,1200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT03_01 := [[1200.000,1360.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT03_02 := [[1825.000,3475.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT03_03 := [[2300.000,3560.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT03_04 := [[2300.000,3400.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T04 raw_to_cnc_04 source=RAW_BUFFER target=CNC_04
  CONST robtarget pT04_00 := [[1200.000,1200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT04_01 := [[1200.000,1360.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT04_02 := [[1825.000,3475.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT04_03 := [[3700.000,3560.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT04_04 := [[3700.000,3400.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T05 cnc_01_to_cmm source=CNC_01 target=CMM_01
  CONST robtarget pT05_00 := [[2300.000,4200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT05_01 := [[2300.000,4040.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT05_02 := [[4940.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT05_03 := [[5100.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T06 cnc_02_to_cmm source=CNC_02 target=CMM_01
  CONST robtarget pT06_00 := [[3700.000,4200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT06_01 := [[3700.000,4040.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT06_02 := [[4940.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT06_03 := [[5100.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T07 cnc_03_to_cmm source=CNC_03 target=CMM_01
  CONST robtarget pT07_00 := [[2300.000,3400.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT07_01 := [[2300.000,3560.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT07_02 := [[4940.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT07_03 := [[5100.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T08 cnc_04_to_cmm source=CNC_04 target=CMM_01
  CONST robtarget pT08_00 := [[3700.000,3400.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT08_01 := [[3700.000,3560.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT08_02 := [[4940.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT08_03 := [[5100.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T09 cmm_to_finished source=CMM_01 target=FINISHED_CONVEYOR
  CONST robtarget pT09_00 := [[5100.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT09_01 := [[4940.000,3600.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT09_02 := [[5325.000,1675.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT09_03 := [[6050.000,1460.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT09_04 := [[6050.000,1300.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T10 cnc_01_to_finished source=CNC_01 target=FINISHED_CONVEYOR
  CONST robtarget pT10_00 := [[2300.000,4200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT10_01 := [[2300.000,4040.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT10_02 := [[2775.000,3475.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT10_03 := [[3625.000,1675.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT10_04 := [[6050.000,1460.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT10_05 := [[6050.000,1300.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T11 cnc_02_to_finished source=CNC_02 target=FINISHED_CONVEYOR
  CONST robtarget pT11_00 := [[3700.000,4200.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT11_01 := [[3700.000,4040.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT11_02 := [[6050.000,1460.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT11_03 := [[6050.000,1300.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T12 cnc_03_to_finished source=CNC_03 target=FINISHED_CONVEYOR
  CONST robtarget pT12_00 := [[2300.000,3400.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT12_01 := [[2300.000,3560.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT12_02 := [[2775.000,3475.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT12_03 := [[3625.000,1675.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT12_04 := [[6050.000,1460.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT12_05 := [[6050.000,1300.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  ! T13 cnc_04_to_finished source=CNC_04 target=FINISHED_CONVEYOR
  CONST robtarget pT13_00 := [[3700.000,3400.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT13_01 := [[3700.000,3560.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT13_02 := [[4175.000,3475.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT13_03 := [[6050.000,1460.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST robtarget pT13_04 := [[6050.000,1300.000,0.000],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];

  PROC main()
    ! --- T01 raw_to_cnc_01 ---
    MoveJ pT01_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT01_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT01_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT01_03, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT01_04, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T02 raw_to_cnc_02 ---
    MoveJ pT02_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT02_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT02_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT02_03, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT02_04, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T03 raw_to_cnc_03 ---
    MoveJ pT03_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT03_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT03_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT03_03, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT03_04, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T04 raw_to_cnc_04 ---
    MoveJ pT04_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT04_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT04_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT04_03, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT04_04, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T05 cnc_01_to_cmm ---
    MoveJ pT05_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT05_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT05_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT05_03, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T06 cnc_02_to_cmm ---
    MoveJ pT06_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT06_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT06_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT06_03, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T07 cnc_03_to_cmm ---
    MoveJ pT07_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT07_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT07_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT07_03, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T08 cnc_04_to_cmm ---
    MoveJ pT08_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT08_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT08_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT08_03, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T09 cmm_to_finished ---
    MoveJ pT09_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT09_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT09_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT09_03, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT09_04, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T10 cnc_01_to_finished ---
    MoveJ pT10_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT10_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT10_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT10_03, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT10_04, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT10_05, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T11 cnc_02_to_finished ---
    MoveJ pT11_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT11_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT11_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT11_03, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T12 cnc_03_to_finished ---
    MoveJ pT12_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT12_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT12_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT12_03, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT12_04, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT12_05, v500, z5, tool_c3\WObj:=wobj_c3;
    ! --- T13 cnc_04_to_finished ---
    MoveJ pT13_00, v800, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT13_01, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT13_02, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT13_03, v500, z10, tool_c3\WObj:=wobj_c3;
    MoveL pT13_04, v500, z5, tool_c3\WObj:=wobj_c3;
  ENDPROC
ENDMODULE

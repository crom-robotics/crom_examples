--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.

--  A watchdog on the deadline: `ros2 run crom_examples watchdog_ada`.
--
--  A controller at 50 Hz whose step must take less than 10 ms. From its cycle 20 on, one
--  step in two takes 15 ms, as on an overloaded machine. With nothing declared CROM only
--  says it, at most every ten seconds; this one stops after 3 misses in its last 5 cycles:
--
--      watchdog_ada         stops when it misses its deadline too often
--      watchdog_ada warn    only warns, and runs its 60 cycles
--      watchdog_ada stuck   its step 10 never ends: after 0.5 s the process ends with code 70
--      watchdog_ada daemon  no slow steps; it stops 2 s after the daemon of the domain is gone
--
--  The other reactions: Crom.Deactivate (inactive until activated again, with
--  `crom lifecycle set`) and Crom.Fault (the error processing of ROS 2). `crom ps` shows
--  why a component was taken out. On_Stale does the same for an input that keeps being
--  stale.
--
--  A step that never ends misses no deadline, since the deadline is checked when it ends:
--  a thread of CROM watches the steps instead. With nothing declared it says it after ten
--  times the deadline (at least one second) and `crom ps` shows it stuck; Stuck_After
--  with On_Stuck => Crom.Stuck_Exit ends the process, for whoever supervises it to start
--  it again.
--
--  The modes, the restarts and the network are kept by the daemon (cromd): without it a
--  cycle goes on, and with nothing declared says it once, when the daemon has been gone
--  for 3 s. On_Daemon_Lost reacts as the others do.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Interfaces;
with Crom;

procedure Watchdog is
   use type Interfaces.Unsigned_64;
   use type Crom.Stop_Reason;

   function Image (Value : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Value), Ada.Strings.Left));

   Mode : constant String :=
     (if Ada.Command_Line.Argument_Count = 0 then "" else Ada.Command_Line.Argument (1));

   procedure Step (Cycle : in out Crom.Cycle) is
   begin
      --  As a call that never returns.
      while Mode = "stuck" and then Cycle.Number = 10 loop
         delay 1.0;
      end loop;
      if Mode /= "daemon" and then Cycle.Number >= 20 and then Cycle.Number mod 2 = 0 then
         delay 0.015;
      end if;
   end Step;

   procedure Run is new Crom.Run_Alone (Step);

   Component : Crom.Component;
   Schedule  : Crom.Schedule := Crom.Hz (50.0);
   Report    : Crom.Run_Report;
begin
   Crom.Init;
   Crom.Create (Component, "watchdog");
   Schedule.Deadline := 0.010;
   Schedule.Max_Cycles := 60;
   if Mode = "stuck" then
      Schedule.Stuck_After := 0.5;
      Schedule.On_Stuck := Crom.Stuck_Exit;
   elsif Mode = "daemon" then
      Schedule.Max_Cycles := 1500;
      Schedule.On_Daemon_Lost := Crom.Stop;
      Schedule.Daemon_Lost_After := 2.0;
   elsif Mode /= "warn" then
      Schedule.On_Miss := Crom.Stop;
      Schedule.Miss_After := 3;
      Schedule.Miss_Within := 5;
   end if;
   Run (Component, Schedule, Report);
   Ada.Text_IO.Put_Line
     ("Stopped: "
      & (if Report.Reason = Crom.By_Deadline_Missed then "the deadline was missed too often"
         elsif Report.Reason = Crom.By_Daemon_Lost then "the daemon of the domain was gone"
         else "its cycles were done")
      & ", after " & Image (Report.Steps) & " steps (" & Image (Report.Deadline_Misses) & " late)");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "watchdog: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Watchdog;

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

--  A simulator that waits for the cycles: `ros2 run crom_examples lockstep_ada`.
--
--  Ten cycles per second, each step working for 150 ms (or the milliseconds given): more
--  than its period, so in real time it cannot keep up. Each second of the domain's time
--  it says how many cycles ran in it and how long it took on the wall. On the clock of the
--  system, or of a Gazebo that runs freely, cycles are skipped. With the clock pinned to a
--  Gazebo that cromd drives in lockstep (`crom clock pin gazebo empty`), the world waits:
--  all ten run in each second of the simulation, which takes longer on the wall: the
--  1.5 s of the steps and the second the world takes to move at its own pace.
--
--      lockstep_ada             150 ms per step, for 10 s of the domain's time
--      lockstep_ada 50 20       50 ms per step (it keeps up), for 20 s

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Real_Time;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom;

procedure Lockstep is
   use type Ada.Real_Time.Time;

   function Image (Value : Long_Long_Integer) return String is
     (Ada.Strings.Fixed.Trim (Long_Long_Integer'Image (Value), Ada.Strings.Left));

   --  Seconds with two decimals.
   function Hundredths (Value : Long_Float) return String is
      Whole : constant Long_Long_Integer := Long_Long_Integer (Long_Float'Floor (Value * 100.0));
      Cents : constant String := Image (Whole mod 100);
   begin
      return Image (Whole / 100) & "." & (if Cents'Length = 1 then "0" & Cents else Cents);
   end Hundredths;

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   Work    : Duration := 0.150;
   Seconds : Long_Float := 10.0;

   --  The second of the domain's time being counted, its cycles, and when it began on the wall.
   Started : Boolean := False;
   Begin_At : Long_Float := 0.0;
   Second  : Long_Long_Integer := -1;
   Cycles  : Natural := 0;
   Wall    : Ada.Real_Time.Time := Ada.Real_Time.Clock;

   procedure Step (Cycle : in out Crom.Cycle) is
      Now   : constant Long_Float := Crom.Seconds (Crom.Now (Cycle));
      Whole : constant Long_Long_Integer := Long_Long_Integer (Long_Float'Floor (Now));
   begin
      if Crom.Time_Reset (Cycle) then
         Say ("The time started again");
         Started := False;
      end if;
      if not Started then
         Started := True;
         Begin_At := Now;
         Second := -1;
      end if;
      if Whole /= Second then
         --  The first second is only part of one: not said.
         if Second >= 0 and then Long_Float (Second) >= Begin_At then
            Say
              ("Second " & Image (Second) & ": " & Image (Long_Long_Integer (Cycles)) & " cycles, "
               & Hundredths (Long_Float (Ada.Real_Time.To_Duration (Ada.Real_Time.Clock - Wall)))
               & " s of wall time");
         end if;
         Second := Whole;
         Cycles := 0;
         Wall := Ada.Real_Time.Clock;
      end if;
      Cycles := Cycles + 1;
      delay Work;
      if Now - Begin_At >= Seconds then
         Crom.Stop (Cycle);
      end if;
   end Step;

   procedure Run is new Crom.Run_Alone (Step);

   Component : Crom.Component;
   Report    : Crom.Run_Report;
   Numbers   : Natural := 0;

begin
   Crom.Init;
   for Index in 1 .. Ada.Command_Line.Argument_Count loop
      declare
         Value : constant Natural := Natural'Value (Ada.Command_Line.Argument (Index));
      begin
         Numbers := Numbers + 1;
         if Numbers = 1 then
            Work := Duration (Value) / 1000.0;
         elsif Numbers = 2 then
            Seconds := Long_Float (Natural'Max (Value, 1));
         end if;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Component, "lockstep");
   Run (Component, Crom.Hz (10.0), Report);
   Say
     ("Stopped: " & Image (Long_Long_Integer (Report.Steps)) & " steps, "
      & Image (Long_Long_Integer (Report.Skipped)) & " skipped");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "lockstep: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Lockstep;

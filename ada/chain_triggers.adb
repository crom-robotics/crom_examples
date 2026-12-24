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

--  A stage that runs at once when another one has new data: `ros2 run crom_examples chain_triggers_ada`.
--
--  A sensor looked at a hundred times per second has new data in one cycle of every three.
--  An estimator that would run ten times per second by itself also runs in the very cycle
--  the sensor says it has news, and never more than twenty times per second:
--
--     100 Hz (a sequence):   sensor (raises "news"), then estimator (10 Hz, on "news", at most 20 Hz)
--
--  News that come too soon wait for the first cycle the estimator may run in; a cycle run for
--  the news puts the next one by the clock a whole period away.
--
--      chain_triggers_ada          until Ctrl-C
--      chain_triggers_ada 100      stop after 100 cycles of the sequence
--
--  `crom trace stats` shows `/estimator:triggered` and `/estimator:deferred`: the cycles run
--  for the news, and the news that had to wait.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom.Activities;
with Interfaces;

procedure Chain_Triggers is

   use type Interfaces.Unsigned_64;

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   --  The cycle of the sequence (the sensor runs in all of them), that of the latest data,
   --  how many there were, and how many estimates.
   Now, Latest, News_Count, Estimates : Interfaces.Unsigned_64 := 0;

   News : aliased Crom.Activities.Trigger;

   type Read_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Read_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Read_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
   begin
      Now := Crom.Number (C);
      if Now mod 3 = 0 then
         Latest := Now;
         News_Count := News_Count + 1;
         News.Raise_It;
      end if;
   end On_Step;

   type Estimate_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Estimate_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Estimate_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
   begin
      Estimates := Estimates + 1;
      Say ("Cycle " & Image (Now) & ": the estimator works on the data of cycle " & Image (Latest));
   end On_Step;

   Sensor, Estimator : Crom.Component;
   Reading    : aliased Read_Step;
   Estimating : aliased Estimate_Step;
   None       : Crom.Activities.Port_Set;
   Sequence   : Crom.Activities.Sequence;
   Schedule   : Crom.Schedule := Crom.Hz (100.0);
   Whole      : Crom.Run_Report;
   Stages     : Crom.Activities.Report_List (1 .. 2);

begin
   Crom.Init;
   for I in 1 .. Ada.Command_Line.Argument_Count loop
      begin
         Schedule.Max_Cycles := Natural'Value (Ada.Command_Line.Argument (I));
         exit when Schedule.Max_Cycles > 0;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Sensor, "sensor");
   Crom.Create (Estimator, "estimator");
   Sequence.Create ("sequence", Schedule);
   News.Create (Sequence, "news");
   Sequence.Add (Sensor, None, Reading'Access, Raises => (1 => News'Unchecked_Access));
   --  10 Hz by itself, and at most 20 with the news.
   Sequence.Add
     (Estimator, None, Estimating'Access, Period => 0.1, On => (1 => News'Unchecked_Access), At_Most => 0.05);
   Sequence.Run (Whole, Stages);
   Say
     ("Stopped: " & Image (Whole.Steps) & " cycles, " & Image (Estimates) & " estimates on " & Image (News_Count)
      & " news");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "on_new_data: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Chain_Triggers;

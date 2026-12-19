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

--  A fast loop and a slow activity, in tasks CROM makes: `ros2 run crom_examples two_rates_ada`.
--
--  A sequence `fast` at 100 Hz runs a sensor and then the controller's `fast` cycles at
--  50 Hz; the controller also plans at 5 Hz in an activity of its own. Nobody writes a
--  task: the run makes them and ends them together.
--
--      two_rates_ada         until Ctrl-C
--      two_rates_ada 6       stop after 6 plans
--
--  `crom ps` shows /sensor and /controller:fast in the loop, and /controller:plan.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom.Activities;
with Interfaces;

procedure Two_Rates is

   use type Interfaces.Unsigned_64;

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   --  One line at a time: the loop and the activity print from their own tasks.
   protected Console is
      procedure Say (Line : String);
   end Console;

   protected body Console is
      procedure Say (Line : String) is
      begin
         Ada.Text_IO.Put_Line (Line);
         Ada.Text_IO.Flush;
      end Say;
   end Console;

   Readings : Interfaces.Unsigned_64 := 0 with Atomic;
   Commands : Interfaces.Unsigned_64 := 0 with Atomic;
   Plans    : Interfaces.Unsigned_64 := 0;

   type Read_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Read_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Read_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
   begin
      Readings := Readings + 1;
   end On_Step;

   type Command_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Command_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Command_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
   begin
      Commands := Commands + 1;
   end On_Step;

   type Plan_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Plan_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Plan_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      N : constant Interfaces.Unsigned_64 := Crom.Number (C);
   begin
      Console.Say
        ("Plan " & Image (N) & ": " & Image (Commands) & " commands on " & Image (Readings) & " readings so far");
      if Plans /= 0 and then N >= Plans then
         Crom.Stop (C);
      end if;
   end On_Step;

   Sensor, Controller : Crom.Component;
   Reading    : aliased Read_Step;
   Commanding : aliased Command_Step;
   Planning   : aliased Plan_Step;
   None       : Crom.Activities.Port_Set;
   Also_None  : Crom.Activities.Port_Set;
   Plan_Ports : Crom.Activities.Port_Set;
   Fast       : aliased Crom.Activities.Sequence;
   Plan       : aliased Crom.Activities.Activity;
   --  The plan, then the loop: its whole and its two components.
   Reports    : Crom.Activities.Report_List (1 .. 4);

begin
   Crom.Init;
   for I in 1 .. Ada.Command_Line.Argument_Count loop
      begin
         Plans := Interfaces.Unsigned_64'Value (Ada.Command_Line.Argument (I));
         exit when Plans > 0;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Sensor, "sensor");
   Crom.Create (Controller, "controller");
   --  The fast loop: the sensor reads, then the controller commands, half as often.
   Fast.Create ("fast", Crom.Hz (100.0));
   Fast.Add (Sensor, None, Reading'Access);
   Fast.Add (Controller, Also_None, Commanding'Access, Cycle_Name => "fast", Period => 0.02);
   --  The slow part: an activity of the controller.
   Plan.Create (Controller, "plan", Crom.Hz (5.0), Plan_Ports, Planning'Access);
   --  Both run until one ends (here, plan): the other ends with it.
   Crom.Activities.Run (Controller, (1 => Plan'Unchecked_Access), (1 => Fast'Unchecked_Access), Reports);
   Console.Say
     ("Stopped: " & Image (Reports (1).Steps) & " plans, " & Image (Reports (4).Steps) & " commands on "
      & Image (Reports (3).Steps) & " readings");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "two_rates: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Two_Rates;

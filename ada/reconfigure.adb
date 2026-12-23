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

--  A robot that configures itself again without ending its run: `ros2 run crom_examples reconfigure_ada`.
--
--  A planner runs in a loop of 100 Hz at the rate its configuration says: the parameter
--  `rate`, 5 Hz. After a second the robot finds that it is too slow and asks for a moment
--  with no step in progress; in it, it goes down, sets the parameter, and comes up again.
--  The loop goes on as it was, and the planner runs at its new rate:
--
--     100 Hz (a loop):   watch (asks for the change in its cycle 100), then plan (at `rate`)
--
--      reconfigure_ada          until Ctrl-C
--      reconfigure_ada 200      stop after 200 cycles of the loop
--
--  `crom lifecycle set /robot ...` asked from outside meanwhile waits for the change.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom.Activities;
with Crom.Parameters;
with Interfaces;

procedure Reconfigure is

   use type Interfaces.Unsigned_64;

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   Robot : Crom.Component;
   Rate  : Crom.Parameters.Param;

   --  The plans made before the change, and after it.
   Before, After : Interfaces.Unsigned_64 := 0;
   Changed       : Boolean := False with Atomic;

   type Configure_Again is new Crom.Quiet_Work with null record;
   overriding procedure Do_Work (W : in out Configure_Again);
   overriding procedure Do_Work (W : in out Configure_Again) is
      pragma Unreferenced (W);

      procedure Take (T : Crom.Transition) is
      begin
         if not Crom.Make_Transition (Robot, T) then
            raise Program_Error with "the robot refused to " & Crom.Transition'Image (T);
         end if;
      end Take;
   begin
      Take (Crom.Deactivate);
      Take (Crom.Cleanup);
      Crom.Parameters.Set (Rate, 20.0);
      Take (Crom.Configure);
      Take (Crom.Activate);
      Changed := True;
      Say ("Configured again: the planner runs at 20 Hz");
   end Do_Work;

   Change : aliased Configure_Again;

   type Watch_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Watch_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Watch_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
   begin
      if Crom.Number (C) = 100 then
         --  Never waits: it is done a moment later, with no step in progress.
         Crom.When_Quiet (Robot, Change'Access);
      end if;
   end On_Step;

   type Plan_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Plan_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Plan_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
   begin
      if Changed then
         After := After + 1;
      else
         Before := Before + 1;
      end if;
   end On_Step;

   type Configured_Rate is new Crom.Activities.Rate_Source with null record;
   overriding function Hertz (R : in out Configured_Rate) return Long_Float;
   overriding function Hertz (R : in out Configured_Rate) return Long_Float is
      pragma Unreferenced (R);
   begin
      return Crom.Parameters.Get_Float (Rate);
   end Hertz;

   Watching  : aliased Watch_Step;
   Planning  : aliased Plan_Step;
   Plan_Rate : aliased Configured_Rate;
   None      : Crom.Activities.Port_Set;
   Rt        : aliased Crom.Activities.Sequence;
   Schedule  : Crom.Schedule := Crom.Hz (100.0);
   --  The loop: its whole and its two parts.
   Reports   : Crom.Activities.Report_List (1 .. 3);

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
   Crom.Create (Robot, "robot");
   Crom.Parameters.Create (Rate, Robot, "rate", 5.0);
   Rt.Create ("rt", Schedule);
   Rt.Add (Robot, None, Watching'Access, Cycle_Name => "watch");
   --  The rate is asked each time the robot becomes active.
   Rt.Add (Robot, None, Planning'Access, Cycle_Name => "plan", Hz_From => Plan_Rate'Access);
   Crom.Activities.Run (Robot, Crom.Activities.No_Activities, (1 => Rt'Unchecked_Access), Reports);
   Say
     ("Stopped: " & Image (Reports (1).Steps) & " cycles, " & Image (Before) & " plans before and " & Image (After)
      & " after");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "reconfigure: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Reconfigure;

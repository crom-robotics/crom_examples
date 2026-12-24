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


--  Two activities of one component, the second woken by the first:
--  `ros2 run crom_examples run_trigger_between_ada`.
--
--  A planner plans every 100 ms and, every second plan, raises a trigger of its component;
--  the follower has no clock: it runs as soon as the trigger is raised (D-161), in its own
--  task, which sleeps in between.
--
--      run_trigger_between_ada        until Ctrl-C
--      run_trigger_between_ada 10     stop after 10 plans

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom.Activities;
with Interfaces;

procedure Run_Trigger_Between is

   use type Interfaces.Unsigned_64;

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   package Planners is

      type Planner;

      type Plan_Step (Node : not null access Planner) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Plan_Step; C : in out Crom.Cycle);

      type Follow_Step (Node : not null access Planner) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Follow_Step; C : in out Crom.Cycle);

      type Planner is new Crom.Component with record
         Plans      : Interfaces.Unsigned_64 := 0;
         Followed   : Interfaces.Unsigned_64 := 0 with Atomic;
         Path_Ready : aliased Crom.Activities.Trigger;
         Planning   : aliased Plan_Step (Planner'Access);
         Following  : aliased Follow_Step (Planner'Access);
         Plan       : Crom.Activities.Activity;
         Follow     : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Planner; Plans : Interfaces.Unsigned_64);

   end Planners;

   package body Planners is

      procedure Create (Node : in out Planner; Plans : Interfaces.Unsigned_64) is
         None : Crom.Activities.Port_Set;
      begin
         Node.Create ("planner");
         Node.Plans := Plans;
         Node.Path_Ready.Create (Node, "path_ready");
         Node.Plan.Create
           (Node, "plan", Crom.Hz (10.0), None, Node.Planning'Access, Raises => (1 => Node.Path_Ready'Unchecked_Access));
         Node.Follow.Create
           (Node, "follow", Crom.On_Trigger, None, Node.Following'Access, On => (1 => Node.Path_Ready'Unchecked_Access));
      end Create;

      overriding procedure On_Step (H : in out Plan_Step; C : in out Crom.Cycle) is
      begin
         if Crom.Number (C) mod 2 = 0 then
            Ada.Text_IO.Put_Line ("Plan " & Image (Crom.Number (C)) & ": a new path");
            Ada.Text_IO.Flush;
            H.Node.Path_Ready.Raise_It;
         end if;
         if H.Node.Plans > 0 and then Crom.Number (C) >= H.Node.Plans then
            Crom.Stop (C);
         end if;
      end On_Step;

      overriding procedure On_Step (H : in out Follow_Step; C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         H.Node.Followed := H.Node.Followed + 1;
         Ada.Text_IO.Put_Line ("Follow: path " & Image (H.Node.Followed));
         Ada.Text_IO.Flush;
      end On_Step;

   end Planners;

   Node    : Planners.Planner;
   Plans   : Interfaces.Unsigned_64 := 0;
   Reports : Crom.Activities.Report_List (1 .. 2);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      begin
         Plans := Interfaces.Unsigned_64'Value (Ada.Command_Line.Argument (1));
      exception
         when Constraint_Error => null;
      end;
   end if;
   Planners.Create (Node, Plans);
   Crom.Activities.Run (Node, Reports);
   Ada.Text_IO.Put_Line (Image (Reports (1).Steps) & " plans, " & Image (Reports (2).Steps) & " paths followed");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "run_trigger_between: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Run_Trigger_Between;

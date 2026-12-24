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


--  One activity in the main task, another in a task of CROM: `ros2 run crom_examples run_calling_thread_ada`.
--
--  A viewer whose drawing must happen in the main task (as a graphics toolkit asks) and a
--  recorder that runs in a task of CROM: In_Calling_Thread keeps `draw` in the task that
--  calls Run, which also makes the transitions between its steps (D-161).
--
--      run_calling_thread_ada        until Ctrl-C
--      run_calling_thread_ada 20     stop after 20 drawings

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Task_Identification;
with Ada.Text_IO;
with Crom.Activities;
with Interfaces;

procedure Run_Calling_Thread is

   use type Interfaces.Unsigned_64;
   use type Ada.Task_Identification.Task_Id;

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   Main : constant Ada.Task_Identification.Task_Id := Ada.Task_Identification.Current_Task;

   package Viewers is

      type Viewer;

      type Draw_Step (Node : not null access Viewer) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Draw_Step; C : in out Crom.Cycle);

      type Record_Step (Node : not null access Viewer) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Record_Step; C : in out Crom.Cycle);

      type Viewer is new Crom.Component with record
         Drawings  : Interfaces.Unsigned_64 := 0;
         Recorded  : Interfaces.Unsigned_64 := 0;
         Drawing   : aliased Draw_Step (Viewer'Access);
         Recording : aliased Record_Step (Viewer'Access);
         Draw      : Crom.Activities.Activity;
         Keep      : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Viewer; Drawings : Interfaces.Unsigned_64);

   end Viewers;

   package body Viewers is

      procedure Create (Node : in out Viewer; Drawings : Interfaces.Unsigned_64) is
         None     : Crom.Activities.Port_Set;
         Here     : Crom.Schedule := Crom.Hz (30.0);
      begin
         Node.Create ("viewer");
         Node.Drawings := Drawings;
         Here.In_Calling_Thread := True;
         Node.Draw.Create (Node, "draw", Here, None, Node.Drawing'Access);
         Node.Keep.Create (Node, "record", Crom.Hz (5.0), None, Node.Recording'Access);
      end Create;

      overriding procedure On_Step (H : in out Draw_Step; C : in out Crom.Cycle) is
      begin
         if Crom.Number (C) mod 10 = 0 then
            Ada.Text_IO.Put_Line
              ("Draw " & Image (Crom.Number (C)) & " in "
               & (if Ada.Task_Identification.Current_Task = Main then "the main thread" else "another thread"));
            Ada.Text_IO.Flush;
         end if;
         if H.Node.Drawings > 0 and then Crom.Number (C) >= H.Node.Drawings then
            Crom.Stop (C);
         end if;
      end On_Step;

      overriding procedure On_Step (H : in out Record_Step; C : in out Crom.Cycle) is
         pragma Unreferenced (C);
      begin
         H.Node.Recorded := H.Node.Recorded + 1;
         Ada.Text_IO.Put_Line
           ("Record " & Image (H.Node.Recorded) & " in "
            & (if Ada.Task_Identification.Current_Task = Main then "the main thread" else "a thread of CROM"));
         Ada.Text_IO.Flush;
      end On_Step;

   end Viewers;

   Node     : Viewers.Viewer;
   Drawings : Interfaces.Unsigned_64 := 0;
   Reports  : Crom.Activities.Report_List (1 .. 2);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      begin
         Drawings := Interfaces.Unsigned_64'Value (Ada.Command_Line.Argument (1));
      exception
         when Constraint_Error => null;
      end;
   end if;
   Viewers.Create (Node, Drawings);
   Crom.Activities.Run (Node, Reports);
   Ada.Text_IO.Put_Line (Image (Reports (1).Steps) & " drawings, " & Image (Reports (2).Steps) & " records");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "run_calling_thread: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Run_Calling_Thread;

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

--  Three components in one process, run in a fixed order: `ros2 run crom_examples pipeline_ada`.
--
--  A sensor publishes a reading, a filter passes it on and a controller works on it, ten
--  times per second. In that order, what the sensor reads in a cycle reaches the
--  controller in that same cycle. With `reverse` they run the other way round, and each
--  one works on what the next one left the cycle before: the reading is two cycles old.
--
--      pipeline_ada              sensor, filter, controller
--      pipeline_ada reverse      controller, filter, sensor
--      pipeline_ada 20           stop after 20 cycles
--
--  `crom ps` shows the three components, and `crom trace gantt` their steps in order.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Crom.Topics;
with Example_Interfaces.String_Msg;
with Interfaces;

procedure Pipeline is

   use Ada.Strings.Unbounded;
   use type Interfaces.Unsigned_64;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   Sensor, Filter, Controller : Crom.Component;
   Raw         : Strings.Output;
   Raw_In      : Strings.Input;
   Filtered    : Strings.Output;
   Filtered_In : Strings.Input;

   --  The steps. Each reading is the number of its cycle.
   type Read_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Read_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Read_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
   begin
      Strings.Set (Raw, (data => To_Unbounded_String (Image (Crom.Number (C)))));
   end On_Step;

   type Pass_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Pass_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Pass_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H, C);
      Reading : Example_Interfaces.String_Msg.Message;
      Found   : Boolean;
   begin
      Strings.Get (Raw_In, Reading, Found);
      if Found then
         Strings.Set (Filtered, Reading);
      end if;
   end On_Step;

   type Decide_Step is new Crom.Activities.Step_Handler with null record;
   overriding procedure On_Step (H : in out Decide_Step; C : in out Crom.Cycle);
   overriding procedure On_Step (H : in out Decide_Step; C : in out Crom.Cycle) is
      pragma Unreferenced (H);
      Reading : Example_Interfaces.String_Msg.Message;
      Found   : Boolean;
   begin
      Strings.Get (Filtered_In, Reading, Found);
      if Found then
         declare
            Number  : constant Interfaces.Unsigned_64 := Crom.Number (C);
            Read_In : constant Interfaces.Unsigned_64 := Interfaces.Unsigned_64'Value (To_String (Reading.data));
         begin
            Say
              ("Cycle " & Image (Number) & ": the controller works on reading " & Image (Read_In) & " ("
               & Image (Number - Read_In) & " cycles old)");
         end;
      end if;
   end On_Step;

   Reading   : aliased Read_Step;
   Passing   : aliased Pass_Step;
   Deciding  : aliased Decide_Step;
   To_Sensor, To_Filter, To_Controller : Crom.Activities.Port_Set;
   Sequence  : Crom.Activities.Sequence;
   Schedule  : Crom.Schedule := Crom.Hz (10.0);
   Whole     : Crom.Run_Report;
   Stages    : Crom.Activities.Report_List (1 .. 3);
   Reverse_Order : Boolean := False;

   procedure Add_Sensor is
   begin
      Sequence.Add (Sensor, To_Sensor, Reading'Access);
   end Add_Sensor;

   procedure Add_Filter is
   begin
      Sequence.Add (Filter, To_Filter, Passing'Access);
   end Add_Filter;

   procedure Add_Controller is
   begin
      Sequence.Add (Controller, To_Controller, Deciding'Access);
   end Add_Controller;

begin
   Crom.Init;
   for I in 1 .. Ada.Command_Line.Argument_Count loop
      declare
         Argument : constant String := Ada.Command_Line.Argument (I);
      begin
         if Argument = "reverse" then
            Reverse_Order := True;
         else
            Schedule.Max_Cycles := Natural'Value (Argument);
         end if;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Sensor, "sensor");
   Crom.Create (Filter, "filter");
   Crom.Create (Controller, "controller");
   Strings.Connect (Raw, Sensor, "/raw");
   Strings.Connect (Raw_In, Filter, "/raw");
   Strings.Connect (Filtered, Filter, "/filtered");
   Strings.Connect (Filtered_In, Controller, "/filtered");
   Crom.Activities.Own (To_Sensor, Raw);
   Crom.Activities.Own (To_Filter, Raw_In);
   Crom.Activities.Own (To_Filter, Filtered);
   Crom.Activities.Own (To_Controller, Filtered_In);
   Sequence.Create ("pipeline", Schedule);
   --  The steps, in the order they are added.
   if Reverse_Order then
      Add_Controller;
      Add_Filter;
      Add_Sensor;
   else
      Add_Sensor;
      Add_Filter;
      Add_Controller;
   end if;
   Sequence.Run (Whole, Stages);
   Say
     ("Stopped: " & Image (Whole.Steps) & " cycles, longest "
      & Image (Interfaces.Unsigned_64 (Long_Float (Whole.Max_Step) * 1.0E6)) & " us");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "pipeline: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Pipeline;

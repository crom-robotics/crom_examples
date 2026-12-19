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

--  One part of a robot whose modes are declared in `modes.system.yaml`:
--  `ros2 run crom_examples rover_ada lidar|camera|stopper`.
--
--  The lidar and the camera publish /scan and /image ten times per second; the stopper
--  holds the robot still. None of them knows about modes: the daemon activates and
--  deactivates them as the mode says (crom mode load modes.system.yaml, then crom mode set
--  degraded, crom mode, crom mode log). The pilot takes a parameter, which Ada does not
--  have yet: rover, rover_cpp or rover_py.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Topics;
with Example_Interfaces.String_Msg;
with Interfaces;

procedure Rover is

   use Ada.Strings.Unbounded;
   use type Interfaces.Unsigned_64;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   function Image (Value : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Value), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   Part : constant String :=
     (if Ada.Command_Line.Argument_Count >= 1 then Ada.Command_Line.Argument (1) else "");

   Component : Crom.Component;
   Output    : Strings.Output;
   Report    : Crom.Run_Report;

   procedure Sense (Cycle : in out Crom.Cycle) is
   begin
      Strings.Set (Output, (data => To_Unbounded_String (Part & " " & Image (Cycle.Number))));
   end Sense;

   procedure Hold (Cycle : in out Crom.Cycle) is
   begin
      if Cycle.Number mod 10 = 1 then
         Say ("Cycle " & Image (Cycle.Number) & ": holding the robot still");
      end if;
      Strings.Set (Output, (data => To_Unbounded_String ("stop")));
   end Hold;

   procedure Run_Sensor is new Crom.Run_Alone (Sense);
   procedure Run_Stopper is new Crom.Run_Alone (Hold);

begin
   Crom.Init;
   if Part = "lidar" or else Part = "camera" then
      declare
         Topic : constant String := (if Part = "lidar" then "/scan" else "/image");
      begin
         Crom.Create (Component, Part);
         Strings.Connect (Output, Component, Topic);
         Say ("The " & Part & " publishes " & Topic);
         Run_Sensor (Component, Crom.Hz (10.0), Report);
      end;
   elsif Part = "stopper" then
      Crom.Create (Component, "stopper");
      Strings.Connect (Output, Component, "/cmd_vel");
      Run_Stopper (Component, Crom.Hz (10.0), Report);
   elsif Part = "pilot" then
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error,
         "rover_ada: the pilot takes a parameter, not in Ada yet: rover, rover_cpp or rover_py pilot");
      Ada.Command_Line.Set_Exit_Status (2);
   else
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "usage: rover_ada lidar|camera|stopper");
      Ada.Command_Line.Set_Exit_Status (2);
   end if;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "rover: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Rover;

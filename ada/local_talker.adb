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

--  A talker whose topic never leaves this machine: `ros2 run crom_examples local_talker_ada`.
--  The components of this machine hear its /chatter; ROS 2 nodes and other machines do not,
--  even when they subscribe to it. `crom why /chatter` says so.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Topics;
with Example_Interfaces.String_Msg;

procedure Local_Talker is

   use Ada.Strings.Unbounded;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   Component : Crom.Component;
   Chatter   : Strings.Output;
   Rate      : Crom.Rate;
   Message   : Example_Interfaces.String_Msg.Message;
   Count     : Long_Long_Integer := 1;
   Here_Only : Crom.Options := Crom.Default_Options;

begin
   Crom.Init;
   Here_Only.Local := True;
   Crom.Create (Component, "local_talker");
   Strings.Connect (Chatter, Component, "/chatter", Here_Only);
   Crom.Start (Rate, 1.0);
   while Crom.Ok loop
      Message.data :=
        To_Unbounded_String
          ("Hello World: " & Ada.Strings.Fixed.Trim (Long_Long_Integer'Image (Count), Ada.Strings.Left));
      Ada.Text_IO.Put_Line ("Publishing here only: '" & To_String (Message.data) & "'");
      Ada.Text_IO.Flush;
      Strings.Set (Chatter, Message);
      Count := Count + 1;
      Crom.Sleep (Rate);
   end loop;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "local_talker: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Local_Talker;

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

--  Prints what it hears of what carries its check (D-110): `ros2 run crom_examples guarded_listener_ada`.
--  The rest it refuses as if it had not come, and CROM says so.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Topics;
with Example_Interfaces.String_Msg;

procedure Guarded_Listener is

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   procedure Print (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Ada.Text_IO.Put_Line ("I heard: [" & Ada.Strings.Unbounded.To_String (Message.data) & "]");
      Ada.Text_IO.Flush;
   end Print;

   procedure Drain is new Strings.Drain (Print);

   Component : Crom.Component;
   Chatter   : Strings.Input;
   Rate      : Crom.Rate;
   Count     : Natural;
   Checked    : Crom.Options := Crom.Default_Options;

begin
   Crom.Init;
   Checked.Integrity := True;
   Crom.Create (Component, "guarded_listener");
   Strings.Connect (Chatter, Component, "/chatter", Checked);
   Crom.Start (Rate, 100.0);
   while Crom.Ok loop
      --  Every writer of the topic is heard, even when several publish between two looks.
      Drain (Chatter, Count);
      Crom.Sleep (Rate);
   end loop;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "guarded_listener: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Guarded_Listener;

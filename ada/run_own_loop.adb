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
--  The program's own loop, without a schedule of CROM: `ros2 run crom_examples run_own_loop_ada`.
--
--  For a program that has a loop of its own: it waits for /chatter (Wait sleeps until
--  something comes, with no rate to choose) and drains what came. CROM does not schedule it:
--  no deadline, no life cycle, nothing in `crom ps` but its ports. The preferred way is an
--  activity on its data and Run (listener_ada).
--
--      run_own_loop_ada        until Ctrl-C
--      run_own_loop_ada 5      stop after 5 messages

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom;
with Example_Interfaces.String_Msg;
with Example_Interfaces.String_Msg.Topics;

procedure Run_Own_Loop is

   package Strings renames Example_Interfaces.String_Msg.Topics;

   Heard : Natural := 0;

   procedure Print (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Ada.Text_IO.Put_Line ("I heard: [" & Ada.Strings.Unbounded.To_String (Message.data) & "]");
      Ada.Text_IO.Flush;
      Heard := Heard + 1;
   end Print;

   procedure Drain is new Strings.Drain (Print);

   Most      : Natural := 0;
   Component : Crom.Component;
   Chatter   : Strings.Input;
   Count     : Natural;
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      Most := Natural'Value (Ada.Command_Line.Argument (1));
   end if;
   Component.Create ("own_loop");
   Strings.Connect (Chatter, Component, "/chatter");
   while Crom.Ok and then (Most = 0 or else Heard < Most) loop
      if Strings.Wait (Chatter, 1.0) then
         Drain (Chatter, Count);
      end if;
   end loop;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "run_own_loop: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Run_Own_Loop;

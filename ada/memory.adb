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

--  How much memory a topic takes, and how it grows: `ros2 run crom_examples memory_ada`.
--  Once per second publishes a longer note on two topics. /notes is elastic, the default:
--  it starts small and its memory grows when a note does not fit, with nothing lost.
--  /notes_fixed is declared fixed with 2 KiB, as real time needs: its memory never grows,
--  and a note that does not fit is refused. `crom topic info /notes` says how often it grew.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Topics;
with Example_Interfaces.String_Msg;

procedure Memory is

   use Ada.Strings.Unbounded;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   function Image (N : Natural) return String is
     (Ada.Strings.Fixed.Trim (Natural'Image (N), Ada.Strings.Left));

   Component : Crom.Component;
   Notes     : Strings.Output;
   Strict    : Strings.Output;
   Rate      : Crom.Rate;
   Note      : Example_Interfaces.String_Msg.Message;
   Count     : Natural := 1;
   Rigid     : Crom.Options := Crom.Default_Options;

begin
   Crom.Init;
   Rigid.Capacity := 2048;
   Rigid.Fixed := True;
   Crom.Create (Component, "memory");
   Strings.Connect (Notes, Component, "/notes");
   Strings.Connect (Strict, Component, "/notes_fixed", Rigid);
   Crom.Start (Rate, 1.0);
   while Crom.Ok loop
      Note.data := To_Unbounded_String ("note " & Image (Count) & ": " & (1 .. 1500 * Count => 'x'));
      Strings.Set (Notes, Note);
      Ada.Text_IO.Put_Line
        ("A note of " & Image (Length (Note.data)) & " characters: /notes has room for "
         & Image (Strings.Capacity (Notes)) & " bytes");
      begin
         Strings.Set (Strict, Note);
         Ada.Text_IO.Put_Line ("  /notes_fixed took it too");
      exception
         when Crom.Too_Large_Error =>
            Ada.Text_IO.Put_Line
              ("  /notes_fixed refused it: it never grows past " & Image (Strings.Capacity (Strict)) & " bytes");
      end;
      Ada.Text_IO.Flush;
      Count := Count + 1;
      Crom.Sleep (Rate);
   end loop;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "memory: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Memory;

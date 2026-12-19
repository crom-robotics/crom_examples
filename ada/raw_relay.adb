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

--  A relay of bytes: `ros2 run crom_examples raw_relay_ada /chatter example_interfaces/msg/String`.
--
--  It reads a topic by the name of its type, its messages as CDR bytes (D-94, D-125), and
--  publishes them as they came on `<topic>_raw`: what a bridge or a recorder does, for any
--  type installed, without a package generated for it. Start `talker` first.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Interfaces;
with Crom;
with Crom.Bytes;
with Crom.Generic_Topics;

procedure Raw_Relay is
   use Ada.Command_Line;

   Topic     : constant String := (if Argument_Count >= 1 then Argument (1) else "/chatter");
   Type_Name : constant String := (if Argument_Count >= 2 then Argument (2) else "example_interfaces/msg/String");
   Me        : Crom.Component;
   Source    : Crom.Generic_Topics.Generic_Input;
   Sink      : Crom.Generic_Topics.Generic_Output;
   Data      : Crom.Bytes.Buffer;
   Available : Boolean;
   Relayed   : Natural := 0;
   Seq       : Interfaces.Unsigned_64 with Unreferenced;
begin
   Crom.Init;
   Crom.Create (Me, "raw_relay");
   Crom.Generic_Topics.Connect (Source, Me, Topic, Type_Name);
   Crom.Generic_Topics.Connect (Sink, Me, Topic & "_raw", Type_Name);
   while Relayed < 10 loop
      if Crom.Generic_Topics.Wait (Source, 1.0) then
         Crom.Generic_Topics.Take (Source, Data, Available);
         if Available then
            Seq := Crom.Generic_Topics.Set (Sink, Crom.Bytes.To_Array (Data));
            Relayed := Relayed + 1;
            Ada.Text_IO.Put_Line
              ("Relayed " & Ada.Strings.Fixed.Trim (Natural'Image (Crom.Bytes.Length (Data)), Ada.Strings.Left)
               & " bytes of " & Type_Name);
            Ada.Text_IO.Flush;
         end if;
      end if;
   end loop;
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "raw_relay: " & Ada.Exceptions.Exception_Message (E));
      Set_Exit_Status (1);
end Raw_Relay;

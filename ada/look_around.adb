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

--  What a tool outside CROM sees of a domain: `ros2 run crom_examples look_around_ada`.
--
--  It asks the core what `crom topic list` and `crom ps` say (D-125), as their `--json`
--  says it: the same text, which a JSON library reads (GNATCOLL.JSON, for one). Here it is
--  printed as it comes. Start `talker` first.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Text_IO;
with Crom;
with Crom.Manage;

procedure Look_Around is
   Me : Crom.Component;
begin
   Crom.Init;
   Crom.Create (Me, "look_around");
   Ada.Text_IO.Put ("topic list: " & Crom.Manage.System_View (Me, "topic list"));
   Ada.Text_IO.Put ("ps: " & Crom.Manage.System_View (Me, "ps"));
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "look_around: " & Ada.Exceptions.Exception_Message (E));
      Ada.Command_Line.Set_Exit_Status (1);
end Look_Around;

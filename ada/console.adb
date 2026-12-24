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

--  A console: what a tool that manages a system does (Crom Manager does it in a browser),
--  without being a component itself. It says every parameter of a component with its value,
--  takes it through a transition if asked, and says what the audit trail wrote: the change,
--  in the name of whoever the console acts for (CROM_ACTOR).
--
--     ros2 run crom_examples run_reconfigure &
--     CROM_ACTOR=console:alice ros2 run crom_examples console_ada /robot deactivate
--
--  Each answer is the JSON text the core gives, as a console passes it to its page.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Maps;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Manage;

procedure Console is

   use Ada.Strings.Unbounded;

   --  Without its last end of line: that of Put_Line.
   function Line (Text : Unbounded_String) return String is
     (To_String (Trim (Text, Ada.Strings.Maps.Null_Set, Ada.Strings.Maps.To_Set (ASCII.LF))));

   Manager : Crom.Manage.Manager;
   Asked   : Crom.Manage.Asked;
   Outcome : Crom.Manage.Asked_Outcome;

begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count not in 1 .. 2 then
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "usage: console_ada <component> [configure|activate|deactivate|cleanup|shutdown]");
      Ada.Command_Line.Set_Exit_Status (2);
      return;
   end if;
   declare
      Node : constant String := Ada.Command_Line.Argument (1);
   begin
      --  The domain of the environment, asked as this program: no component of its own.
      Manager.Create (Timeout => 5.0);
      Manager.System_View ("param describe", Asked, Node);
      Outcome := Asked.Wait (10.0);
      if not Outcome.Done then
         raise Crom.Argument_Error with To_String (Outcome.Why);
      end if;
      Ada.Text_IO.Put_Line (Line (Outcome.Told));
      if Ada.Command_Line.Argument_Count = 2 then
         declare
            Name : constant String := Ada.Command_Line.Argument (2);
            T    : Crom.Transition;
         begin
            begin
               T := Crom.Transition'Value (Name);
            exception
               when Constraint_Error => raise Crom.Argument_Error with "'" & Name & "' is not a transition";
            end;
            Manager.Transition (Node, T, Asked);
            Outcome := Asked.Wait (10.0);
            Ada.Text_IO.Put_Line
              (Node & " " & Name & ": "
               & (if Outcome.Done then "done" else "not done (" & To_String (Outcome.Why) & ")"));
         end;
      end if;
      --  Who changed what in the last minute, this console among them.
      Ada.Text_IO.Put_Line (Line (To_Unbounded_String (Crom.Manage.System_View ("audit", "1min"))));
   end;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "console: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Console;

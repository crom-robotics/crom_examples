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

--  The action client of the ROS 2 tutorials, as a CROM component in Ada:
--  `ros2 run crom_examples fibonacci_action_client_ada 10`.
--
--  Asks /fibonacci for the first numbers of the sequence (order 10 if none is given), prints
--  the news while they are computed, and the result. With a second number, it asks the
--  server to stop after that many news: `fibonacci_action_client_ada 30 3`. It sends the
--  goal and looks now and then, as the step of a component would.

with Ada.Calendar;
with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Interfaces;
with Crom;
with Crom.Actions;
with Example_Interfaces.Fibonacci_Feedback;
with Example_Interfaces.Fibonacci_Goal;
with Example_Interfaces.Fibonacci_Result;

procedure Fibonacci_Action_Client is

   package Goal renames Example_Interfaces.Fibonacci_Goal;
   package Result renames Example_Interfaces.Fibonacci_Result;
   package News renames Example_Interfaces.Fibonacci_Feedback;

   package Fibonacci is new Crom.Actions
     ("example_interfaces/action/Fibonacci",
      Goal.Message, Goal.Encode, Goal.Decode,
      Result.Message, Result.Encode, Result.Decode,
      News.Message, News.Encode, News.Decode);

   use Ada.Strings.Unbounded;
   use type Ada.Calendar.Time;
   use type Fibonacci.Goal_Status;

   function Image (N : Interfaces.Integer_32) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Integer_32'Image (N), Ada.Strings.Left));

   function Argument (N : Positive; Default : Integer) return Integer is
     (if Ada.Command_Line.Argument_Count >= N then Integer'Value (Ada.Command_Line.Argument (N)) else Default);

   Component  : Crom.Component;
   Client     : Fibonacci.Client;
   Asked      : constant Goal.Message := (order => Interfaces.Integer_32 (Argument (1, 10)));
   Stop_After : constant Natural := Argument (2, 0);
   Heard      : Natural := 0;
   Said       : News.Message;
   Status     : Fibonacci.Goal_Status;
   Final      : Result.Message;
   Available  : Boolean;
   Text       : Unbounded_String;
   Deadline   : constant Ada.Calendar.Time := Ada.Calendar.Clock + 60.0;

   --  Every piece of news that came, in order.
   procedure Tell_The_News is
   begin
      loop
         Fibonacci.Next_Feedback (Client, Said, Available, Latest => False);
         exit when not Available;
         Text := Null_Unbounded_String;
         for N of Said.sequence loop
            Append (Text, (if Length (Text) = 0 then "" else " ") & Image (N));
         end loop;
         Ada.Text_IO.Put_Line ("Feedback: " & To_String (Text));
         Ada.Text_IO.Flush;
         Heard := Heard + 1;
         if Heard = Stop_After then
            Ada.Text_IO.Put_Line ("Asking the server to stop");
            Fibonacci.Stop (Client);
         end if;
      end loop;
   end Tell_The_News;

begin
   Crom.Init;
   Crom.Create (Component, "fibonacci_action_client");
   Fibonacci.Connect (Client, Component, "/fibonacci");
   Ada.Text_IO.Put_Line ("Sending goal: order " & Image (Asked.order));
   Ada.Text_IO.Flush;
   while not Fibonacci.Ready (Client) loop
      if Ada.Calendar.Clock > Deadline then
         raise Crom.Unanswered_Error with "nobody serves /fibonacci";
      end if;
      delay 0.02;
   end loop;
   Fibonacci.Send (Client, Asked);
   while Crom.Ok loop
      if Fibonacci.Wait (Client, 0.05) then
         Tell_The_News;
      end if;
      Fibonacci.Outcome (Client, Status, Final, Available);
      if Available then
         --  News said before it ended and not told yet.
         Tell_The_News;
         exit;
      end if;
      if Ada.Calendar.Clock > Deadline then
         Fibonacci.Stop (Client);
         raise Crom.Unanswered_Error with "the goal did not end in 60 s";
      end if;
   end loop;
   Text := Null_Unbounded_String;
   for N of Final.sequence loop
      Append (Text, (if Length (Text) = 0 then "" else " ") & Image (N));
   end loop;
   Ada.Text_IO.Put_Line
     ((case Status is
         when Fibonacci.Succeeded => "Result",
         when Fibonacci.Canceled  => "Canceled, with",
         when Fibonacci.Aborted   => "Aborted, with") & ": " & To_String (Text));
   if Status = Fibonacci.Aborted then
      Ada.Command_Line.Set_Exit_Status (1);
   end if;
exception
   when E : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "fibonacci_action_client: " & Ada.Exceptions.Exception_Message (E));
      Ada.Command_Line.Set_Exit_Status (1);
end Fibonacci_Action_Client;

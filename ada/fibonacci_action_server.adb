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

--  The action of the ROS 2 tutorials, served by a CROM component in Ada:
--  `ros2 run crom_examples fibonacci_action_server_ada`.
--
--  Serves example_interfaces/action/Fibonacci on /fibonacci: asked for an order, it computes
--  that many numbers of the sequence, one per cycle, and tells each as news. There is no
--  callback and no task: five times per second the step takes the goals it wants, moves the
--  one it pursues a number forward, and says how it is going or how it ended.

with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Interfaces;
with Crom;
with Crom.Actions;
with Example_Interfaces.Fibonacci_Feedback;
with Example_Interfaces.Fibonacci_Goal;
with Example_Interfaces.Fibonacci_Result;

procedure Fibonacci_Action_Server is

   package Goal renames Example_Interfaces.Fibonacci_Goal;
   package Result renames Example_Interfaces.Fibonacci_Result;
   package News renames Example_Interfaces.Fibonacci_Feedback;

   package Fibonacci is new Crom.Actions
     ("example_interfaces/action/Fibonacci",
      Goal.Message, Goal.Encode, Goal.Decode,
      Result.Message, Result.Encode, Result.Decode,
      News.Message, News.Encode, News.Decode);

   use type Interfaces.Integer_32;

   function Image (N : Integer) return String is (Ada.Strings.Fixed.Trim (Integer'Image (N), Ada.Strings.Left));

   Component : Crom.Component;
   Server    : Fibonacci.Server;
   Sequence  : News.sequence_Vectors.Vector;

   --  The orders whose numbers fit in the message: the others never reach the step.
   function Fits (G : Goal.Message) return Boolean is (G.order >= 0 and then G.order <= 45);

   procedure Take_Those_That_Fit is new Fibonacci.Decide_All (Fits);

   procedure Step (Cycle : in out Crom.Cycle) is
      pragma Unreferenced (Cycle);
      G                  : Goal.Message;
      Available, Started : Boolean;
      So_Far             : Result.Message;
   begin
      Take_Those_That_Fit (Server);
      Fibonacci.Current (Server, G, Available, Started);
      if not Available then
         return;
      end if;
      if Started then
         Crom.Log_Info (Component, "Working on a goal: order " & Image (Integer (G.order)));
         Sequence.Clear;
         Sequence.Append (0);
         Sequence.Append (1);
      end if;
      for N of Sequence loop
         So_Far.sequence.Append (N);
      end loop;
      if Fibonacci.Stop_Requested (Server) then
         Crom.Log_Info (Component, "Stopped after " & Image (Integer (Sequence.Length)) & " numbers");
         Fibonacci.Finish (Server, Fibonacci.Canceled, So_Far);
      elsif Integer (Sequence.Length) >= Integer (G.order) + 2 then
         Crom.Log_Info (Component, "Goal reached");
         Fibonacci.Finish (Server, Fibonacci.Succeeded, So_Far);
      else
         declare
            Next : constant Interfaces.Integer_32 :=
              Sequence.Last_Element + Sequence.Element (Sequence.Last_Index - 1);
         begin
            Sequence.Append (Next);
         end;
         Fibonacci.Send_Feedback (Server, (sequence => Sequence));
      end if;
   end Step;

   procedure Run is new Crom.Run_Alone (Step);

   Report : Crom.Run_Report;

begin
   Crom.Init;
   Crom.Create (Component, "fibonacci_action_server");
   Fibonacci.Serve (Server, Component, "/fibonacci");
   Crom.Log_Info (Component, "Ready to compute Fibonacci sequences");
   Run (Component, Crom.Hz (5.0), Report);
exception
   when E : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "fibonacci_action_server: " & Ada.Exceptions.Exception_Message (E));
      raise;
end Fibonacci_Action_Server;

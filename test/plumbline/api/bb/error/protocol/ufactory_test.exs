# SPDX-FileCopyrightText: 2026 Holden Oullette
#
# SPDX-License-Identifier: Apache-2.0

defmodule Plumbline.Api.BB.Ufactory.ErrorContract do
  @moduledoc false

  # These are the reviewed fields shared by all BB.Error exceptions.
  # Build the expected declarations from literals, independently of the
  # compiled structs and specs that Plumbline inspects.
  @common [:__exception__, :bread_crumbs, :class, :path, :splode, :stacktrace, :vars]

  defmacro error_api(module, attributes, extra \\ []) do
    fields = Enum.sort(@common ++ attributes)
    struct_fields = for key <- fields, do: {key, :optional}
    types = for key <- fields, do: {key, quote(do: term())}

    quote do
      public_api unquote(module) do
        @struct unquote(struct_fields)
        @function exception: 0
        @spec exception(opts :: Keyword.t()) :: %unquote(module){unquote_splicing(types)}
        unquote_splicing(Keyword.values(extra))
      end
    end
  end
end

defmodule Plumbline.Api.BB.Ufactory.ErrorTest do
  use Plumbline.APICase, async: true

  import Plumbline.Api.BB.Ufactory.ErrorContract

  error_api(BB.Error.Protocol.Ufactory.CommandFailed, [:operation, :reason])
  error_api(BB.Error.Protocol.Ufactory.CommandRejected, [:description, :register, :status_byte])
  error_api(BB.Error.Protocol.Ufactory.ConnectionError, [:host, :port, :reason])

  error_api BB.Error.Protocol.Ufactory.HardwareFault, [:description, :error_code] do
    @spec describe(non_neg_integer()) :: String.t()
  end
end
